"""Run the coupled TGax S2, S3, S4 and S4a scenarios."""
import argparse
import csv
from math import dist
from pathlib import Path
import shutil
import sys

import yaml

from tgax import config
from tgax.analysis import baseline
from tgax.geometry import enterprise, indoor_small_bss, outdoor_large_bss, outdoor_residential
from tgax.nodes import drop_s2, drop_s3, drop_s4, drop_s4a
from tgax.ns3 import run

CONFIG_DIR = Path(__file__).resolve().parents[2] / "config/tgax"
PROFILE = CONFIG_DIR / "scenario_entrypoint.yaml"
SCENARIOS = {
    "s2": ("s2_enterprise", enterprise.build, drop_s2.drop),
    "s3": ("s3_indoor_small_bss", indoor_small_bss.build, drop_s3.drop),
    "s4": ("s4_outdoor", outdoor_large_bss.build, drop_s4.drop),
    "s4a": ("s4a_outdoor_residential", outdoor_residential.build, drop_s4a.drop),
}


def _intersects_room(start, end, room):
    """Test whether a segment traverses the interior of a room's bounding box."""
    entry, exit_ = 0.0, 1.0
    for start_axis, end_axis, lower, upper in zip(start, end, *room, strict=True):
        span = end_axis - start_axis
        if span == 0:
            if not lower < start_axis < upper:
                return False
            continue
        crossings = sorted(((lower - start_axis) / span, (upper - start_axis) / span))
        entry = max(entry, crossings[0])
        exit_ = min(exit_, crossings[1])
        if entry >= exit_:
            return False
    return True


def _s4a_smoke_links(ranked, nodes, aps):
    """Select one link per category from distinct source cells."""
    cross = next(link for link in ranked if link[2] == "outdoor-to-indoor")
    selected = [cross]
    used_cells = {nodes[cross[0]].bss}

    def endpoints(link):
        sta, ap, _ = link
        return nodes[sta].pos, aps[ap].pos

    for kind in ("outdoor", "indoor"):
        per_cell = {}
        for link in ranked:
            cell = nodes[link[0]].bss
            if link[2] == kind and cell not in used_cells:
                per_cell.setdefault(cell, link)
        reference = [point for link in selected for point in endpoints(link)]
        selected_link = max(per_cell.values(), key=lambda link: min(
            dist(point, other) for point in endpoints(link) for other in reference
        ))
        selected.append(selected_link)
        used_cells.add(nodes[selected_link[0]].bss)
    return [selected[1], selected[2], cross]


def build_topology(scenario, cfg, out_dir, variant, seed, smoke_bsses=None):
    """Build the scene and translate seeded serving APs to runner BSS indices."""
    _, build, drop = SCENARIOS[scenario]
    geo = build(cfg, out_dir, variant=variant)
    nodes = drop(cfg, geo, seed)
    aps = {i: node for i, node in enumerate(nodes) if node.role == "AP"}
    apartments = {node.apartment: i for i, node in aps.items() if node.apartment >= 0}
    links = []
    for i, node in enumerate(nodes):
        if node.role != "STA":
            continue
        ap = node.serving_ap if node.serving_ap >= 0 else apartments[node.apartment]
        kind = scenario
        if scenario == "s4a":
            if node.apartment < 0:
                kind = "outdoor"
            elif node.pos[2] == cfg["nodes"]["sta_height_m"]["value"]:
                kind = "outdoor-to-indoor"
            else:
                kind = "indoor"
        links.append((i, ap, kind))
    full_counts = {"n_aps": len(aps), "n_stas": len(links)}

    if smoke_bsses is not None:
        # Preserve the scene and serving APs. For the cross-building smoke
        # link, count room envelopes before comparing distances.
        def smoke_order(link):
            sta, ap, kind = link
            start, end = nodes[sta].pos, aps[ap].pos
            rooms = (sum(_intersects_room(start, end, room) for room in geo["apartment_boxes"])
                     if kind == "outdoor-to-indoor" else 0)
            return rooms, dist(start, end)

        ranked = sorted(links, key=smoke_order)
        if scenario == "s4a":
            links = _s4a_smoke_links(ranked, nodes, aps)
        else:
            chosen = {}
            for link in ranked:
                chosen.setdefault(link[1], link)
                if len(chosen) == smoke_bsses:
                    break
            links = list(chosen.values())
        selected = {ap for _, ap, _ in links}
        aps = {i: node for i, node in aps.items() if i in selected}

    ap_index = {i: index for index, i in enumerate(aps)}
    stations = [
        {"sta_node_index": i, "ap_node_index": ap, "bss": ap_index[ap], "kind": kind}
        for i, ap, kind in links
    ]
    if scenario == "s4a":
        for station in stations:
            station["source_cell"] = nodes[station["sta_node_index"]].bss
    return {
        "scenario": scenario.upper(), "scene_xml": str(Path(geo["scene_xml"]).resolve()),
        "variant": variant, "seed": seed,
        "n_aps": len(aps), "n_stas": len(stations), "unrestricted_drop": full_counts,
        "ap_node_indices": list(aps), "links": stations,
        "ap_positions": [node.pos for node in aps.values()],
        "sta_positions": [nodes[i].pos for i, _, _ in links],
        "sta_bss": [link["bss"] for link in stations],
    }


def check_associations(path, sta_bss):
    """Check that the configured serving BSS matches the native MAC output."""
    with path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    if [(int(row["sta_index"]), int(row["bss"])) for row in rows] != list(enumerate(sta_bss)):
        raise run.SimulationError(f"Association rows differ from topology in {path}")
    mismatches = [row for row in rows if row["observed_bssid"] != row["expected_bssid"]]
    if mismatches:
        raise run.SimulationError(f"Serving BSSID mismatch in {path}: {mismatches[:5]}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", choices=SCENARIOS)
    parser.add_argument("--variant", choices=("mini", "full"), default="mini")
    parser.add_argument("--profile", choices=("smoke", "cochannel"), default="smoke")
    parser.add_argument("--phy", choices=("siso", "su-mimo"), default="siso")
    parser.add_argument("--array-polarization", choices=("V", "VH"),
                        help="Override the 2×2 SU-MIMO array polarization")
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--ns3-root", type=Path)
    parser.add_argument("--server-url", default=run.DEFAULT_SERVER_URL)
    parser.add_argument("--prepare-only", action="store_true")
    args = parser.parse_args(argv)

    scenario_file = CONFIG_DIR / (SCENARIOS[args.scenario][0] + ".yaml")
    cfg = config.load(scenario_file)
    profiles = config.load(PROFILE)
    profile = profiles[args.profile]
    radio = config.load(CONFIG_DIR / "s1_entrypoint.yaml")[args.phy]
    if args.array_polarization and args.phy != "su-mimo":
        parser.error("--array-polarization applies to 2×2 SU-MIMO")
    polarization = "V"
    if args.phy == "su-mimo":
        polarization = args.array_polarization or profile.get("su_mimo_polarization", {}).get("value", "V")

    if args.scenario == "s3":
        # The co-channel entry point uses the alternative documented in [0980].
        cfg["geometry"]["reuse"] = profiles["s3"]["reuse"]
    rts_cts = (args.scenario == "s4a" and args.profile == "smoke"
               and profiles["s4a"]["smoke_rts_cts"]["value"])
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    (out / "scenario.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))
    shutil.copyfile(PROFILE, out / "entrypoint.yaml")
    shutil.copyfile(CONFIG_DIR / "s1_entrypoint.yaml", out / "phy_profiles.yaml")

    def prepare(cfg, out_dir, variant, seed):
        limit = profile.get("bss_count", {}).get("value")
        topo = build_topology(args.scenario, cfg, out_dir, variant, seed, limit)
        topology_record = dict(topo, profile=args.profile, phy=args.phy,
                               array_polarization=polarization, rts_cts=rts_cts, git_hash=run._git_hash(),
                               package_versions=run._package_versions(), python=sys.version)
        (out_dir / "topology.yaml").write_text(yaml.safe_dump(topology_record, sort_keys=False))
        return topo

    if args.prepare_only:
        topo = prepare(cfg, out, args.variant, args.seed)
        print(f"{topo['scenario']}: {topo['n_aps']} APs, {topo['n_stas']} STAs -> {out}")
        return

    baseline.run_baseline(
        cfg, variant=args.variant, seed=args.seed, out_dir=out, server_url=args.server_url,
        run_s=profile.get("duration_s", cfg["sim"]["duration_s"])["value"],
        traffic_start_s=cfg["sim"]["warmup_s"]["value"],
        data_rate_mbps=profile["offered_rate_mbps"]["value"],
        mcs=cfg["phy"]["mcs"]["value"],
        channel=profiles["channel"]["number"]["value"],
        channel_width_mhz=cfg["phy"]["bandwidth_mhz"]["value"],
        tx_power_dbm=cfg["phy"]["ap_tx_power_dbm"]["value"],
        noise_figure_db=cfg["phy"]["noise_figure_db"]["value"],
        topology_builder=prepare,
        simulation_overrides={
            "stage": 15, "profile": args.profile, "per_bss_ssid": True,
            "dual_polarization": polarization == "VH", "rts_cts": rts_cts,
            "ns3_root": str(args.ns3_root.resolve()) if args.ns3_root else None,
            "mimo_mode": radio["mode"]["value"], "ap_antennas": radio["antennas"]["value"],
            "sta_antennas": radio["antennas"]["value"],
        },
    )
    topo = yaml.safe_load((out / "topology.yaml").read_text())
    check_associations(out / "sim/associations.csv", topo["sta_bss"])


if __name__ == "__main__":
    main()
