"""Stage-6 baseline S1 KPI run: mini scene, seeded node drop, coupled ns-3 +
Sionna RT simulation, then the first KPI tables/plots.

Pipeline (AGENTS.md rule 8: every run writes config copy + git hash + versions
+ seed into its output folder; the simulation manifest is written by
:func:`tgax.ns3.run.simulate`, the baseline-level manifest by this module):

  1. build the mini S1 scene (:func:`tgax.geometry.residential.build`,
     variant="mini" - deterministic, no randomness);
  2. drop nodes (:func:`tgax.nodes.drop.drop`, seeded) -> one AP + N STAs per
     apartment (mini: 4 apartments -> 4 APs + 40 STAs, 10 per BSS);
  3. run the coupled simulation (:func:`tgax.ns3.run.simulate`) -> per-STA KPI
     DataFrame (throughput, mean SNR / path loss / rx power);
  4. KPIs (:mod:`tgax.analysis.kpis`): per-STA throughput CDF, cell-edge rate,
     Jain fairness (per-BSS + system), 95% CI of the mean throughput;
  5. write tables (CSV) + plots (PNG, axis labels WITH units, rule 10) + a
     baseline manifest into the output dir. Large simulation data (phy_rx.csv,
     throughput_series.csv) stays under ``<out>/sim/`` and out of git.

The baseline runs 1x1 SISO: the example's MRT beamforming path is single-AP /
single-STA only and SISO mode requires apAntennas==1 (D-stage5-2); the 2Tx
beamforming gain is covered by Stage-5 test 5b, not here.

Usage (on ai1, project env active, Sionna RT server listening):

    python -m tgax.analysis.baseline --variant mini --seed 1 \
        --out results/stage6/baseline_mini --server-url tcp://localhost:5555
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")  # headless host (no display on ai1)
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import yaml

ROOT = Path(__file__).resolve().parent.parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tgax import config as cfgmod  # noqa: E402
from tgax.analysis import kpis  # noqa: E402
from tgax.geometry import residential  # noqa: E402
from tgax.nodes import drop as dropmod  # noqa: E402
from tgax.ns3 import run as ns3run  # noqa: E402

# Cell-edge definition (docs/DECISIONS.md D-stage6-1): a STA is "cell-edge" when
# its mean goodput is below CELL_EDGE_FRACTION x the system-median goodput. The
# fraction is a documented convention (no IEEE cell-edge rate exists in [0980]);
# the throughput CDF is plotted so any other threshold can be read off directly.
CELL_EDGE_FRACTION = 0.5


def load_s1_config() -> dict:
    """Validated S1 scenario config (rule 8: parameters from YAML, not magic)."""
    return cfgmod.load(str(ROOT / "config" / "tgax" / "s1_residential.yaml"))


def build_scene_and_nodes(cfg: dict, geo_dir: Path, variant: str, seed: int) -> dict:
    """Build the scene and drop nodes; return scene + position lists.

    One AP per apartment ([0980] S1), so the BSS index of a STA equals its
    apartment index (APs are dropped in apartment order).
    """
    geo = residential.build(cfg, geo_dir, variant=variant)
    nodes = dropmod.drop(cfg, geo, seed)
    ap_nodes = [n for n in nodes if n.role == "AP"]
    sta_nodes = [n for n in nodes if n.role == "STA"]
    if not ap_nodes or not sta_nodes:
        raise RuntimeError(f"node drop produced no AP/STA nodes (variant={variant})")
    return {
        "scene_xml": str(geo["scene_xml"]),
        "ap_positions": [n.pos for n in ap_nodes],
        "sta_positions": [n.pos for n in sta_nodes],
        "sta_bss": [n.apartment for n in sta_nodes],
        "n_aps": len(ap_nodes),
        "n_stas": len(sta_nodes),
        "variant": variant,
        "seed": seed,
    }


def baseline_config(topo: dict, server_url: str, *, run_s: float, traffic_start_s: float,
                    data_rate_mbps: float, mcs: int, channel: int, channel_width_mhz: int,
                    tx_power_dbm: float, noise_figure_db: float,
                    rate_adaptation: str = "fixed", run_timeout_s: float = 7200.0) -> dict:
    """Config dict for :func:`tgax.ns3.run.simulate` (Stage-5 smoke baseline PHY:
    5 GHz channel 42, 80 MHz, fixed MCS, saturated full-buffer offer).

    ``run_timeout_s`` defaults to 7200 s (2 h), NOT the runner default of 1800 s:
    the 44-node multi-BSS run processes every PPDU at every node (44 PHY RX trace
    callbacks each) under heavy co-channel contention and measured ~285x real-time
    (6.31 s of sim time in 1800 s wall clock before the Stage-5 default killed it;
    full 10 s run ~48 min projected). The 1800 s default was calibrated for the
    single-link smoke runs (fix attempt 1/3, rule 5)."""
    return {
        "run_timeout_s": run_timeout_s,
        "scene": topo["scene_xml"],
        "server_url": server_url,
        "ap_positions": topo["ap_positions"],
        "sta_positions": topo["sta_positions"],
        "sta_bss": topo["sta_bss"],
        "run_s": run_s,
        "traffic_start_s": traffic_start_s,
        "data_rate_mbps": data_rate_mbps,
        "rate_adaptation": rate_adaptation,
        "mcs": mcs,
        "channel": channel,
        "channel_width_mhz": channel_width_mhz,
        "tx_power_dbm": tx_power_dbm,
        "noise_figure_db": noise_figure_db,
        "ap_antennas": 1,
        "sta_antennas": 1,
        "mimo_mode": "siso",
    }


def compute_kpis(df: pd.DataFrame, cell_edge_fraction: float = CELL_EDGE_FRACTION) -> dict:
    """Per-STA throughput CDF, cell-edge rate, Jain fairness, 95% CI of the mean."""
    tput = df["throughput_mbps"].to_numpy(dtype=float)
    if tput.size == 0:
        raise RuntimeError("KPI DataFrame is empty")
    if not np.all(np.isfinite(tput)):
        bad = int(np.count_nonzero(~np.isfinite(tput)))
        raise RuntimeError(f"{bad} STA(s) have non-finite throughput (no data decoded?)")

    xs, ps = kpis.empirical_cdf(tput)
    bss_values = sorted(int(b) for b in df["bss"].unique())
    cdf_by_bss = {b: kpis.empirical_cdf(df.loc[df["bss"] == b, "throughput_mbps"].to_numpy(dtype=float))
                  for b in bss_values}

    jain_system = kpis.jain_fairness(tput)
    jain_by_bss = {}
    for bss, group in df.groupby("bss"):
        throughput = group["throughput_mbps"].to_numpy(dtype=float)
        # A silent BSS has a zero denominator in Jain's index.
        jain_by_bss[int(bss)] = (
            kpis.jain_fairness(throughput) if np.any(throughput) else float("nan")
        )

    median_tput = float(np.median(tput))
    threshold = cell_edge_fraction * median_tput
    cell_edge_rate = float(np.mean(tput < threshold))

    mean_tput = float(np.mean(tput))
    # Single-sample runs (Stage-7 mrt_2tx: MRT supports exactly 1 AP + 1 STA,
    # tgax_wifi_sim.cc:760-765) have no variance: the t-based CI is undefined
    # (kpis.confidence_interval requires n >= 2 by Stage-6 contract), so report
    # (nan, nan) instead of inventing an interval.
    ci95 = (kpis.confidence_interval(tput, 0.95) if tput.size >= 2
            else (float("nan"), float("nan")))

    # D-stage5-4 (option A): PHY-effective SINR is the comparable SNR scalar
    # across siso_1x1 / mrt_2tx (mean_snr_db is the ns-3.40 wideband scalar,
    # whose meaning differs per mode). kpi.csv carries the per-STA mean
    # (mean_effective_snr_db); STAs without any effective-SINR sample (cold
    # start) are NaN by design -> nanmean over the finite ones, NaN if none.
    # NaN when the column is absent (kpi.csv from pre-export runs).
    if "mean_effective_snr_db" in df.columns:
        vals = df["mean_effective_snr_db"].to_numpy(dtype=float)
        mean_eff = float(np.nanmean(vals)) if np.isfinite(vals).any() else float("nan")
    else:
        mean_eff = float("nan")

    return {
        "cdf_xs": xs,
        "cdf_ps": ps,
        "cdf_by_bss": cdf_by_bss,
        "bss_values": bss_values,
        "jain_system": jain_system,
        "jain_by_bss": jain_by_bss,
        "median_tput_mbps": median_tput,
        "mean_tput_mbps": mean_tput,
        "cell_edge_fraction": cell_edge_fraction,
        "cell_edge_threshold_mbps": threshold,
        "cell_edge_rate": cell_edge_rate,
        "ci95_tput_mbps": ci95,
        "mean_effective_snr_db": mean_eff,
        "n_stas": int(tput.size),
        "n_bss": len(bss_values),
    }


def plot_cdf_system(k: dict, out_path: Path) -> None:
    """System-wide per-STA throughput CDF (step plot, units on both axes)."""
    fig, ax = plt.subplots(figsize=(6, 4), layout="constrained")
    ax.step(k["cdf_xs"], k["cdf_ps"], where="post", color="tab:blue", lw=2,
            label="system (all STAs)")
    for b in k["bss_values"]:
        xb, pb = k["cdf_by_bss"][b]
        ax.step(xb, pb, where="post", lw=1.2, alpha=0.7, label=f"BSS {b}")
    ax.axvline(k["median_tput_mbps"], color="gray", ls="--", lw=1,
               label=f"median = {k['median_tput_mbps']:.1f} Mbps")
    ax.set_xlabel("Per-STA mean goodput [Mbps]")
    ax.set_ylabel("CDF  P(throughput $\\leq$ x)")
    ax.set_title("S1 mini baseline: per-STA throughput CDF")
    ax.legend(loc="lower right", fontsize=8)
    ax.grid(alpha=0.3)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def plot_fairness(k: dict, out_path: Path) -> None:
    """Jain fairness per BSS + system-wide (bar chart, unitless index 0..1)."""
    labels = [f"BSS {b}" for b in k["bss_values"]] + ["system"]
    values = [k["jain_by_bss"][b] for b in k["bss_values"]] + [k["jain_system"]]
    fig, ax = plt.subplots(figsize=(6, 4), layout="constrained")
    bars = ax.bar(labels, values, color="tab:green", alpha=0.85)
    ax.axhline(1.0, color="gray", ls="--", lw=1, label="perfect fairness (1.0)")
    ax.set_xlabel("BSS")
    ax.set_ylabel("Jain's fairness index [-]")
    ax.set_ylim(0, 1.05)
    ax.set_title("S1 mini baseline: Jain fairness of per-STA goodput")
    ax.legend(fontsize=8)
    ax.grid(axis="y", alpha=0.3)
    for bar, v in zip(bars, values):
        ax.text(bar.get_x() + bar.get_width() / 2,
                v + 0.02 if np.isfinite(v) else 0.02,
                f"{v:.3f}" if np.isfinite(v) else "undefined",
                ha="center", va="bottom", fontsize=8)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def write_kpi_table(df: pd.DataFrame, k: dict, out_dir: Path) -> Path:
    """Per-STA KPI table (CSV) + a one-row summary (CSV)."""
    table_path = out_dir / "kpi_table.csv"
    cols = ["sta_index", "bss", "ap_node_id", "x", "y", "z",
            "throughput_mbps", "mean_snr_db", "mean_path_loss_db", "mean_rx_power_dbm",
            "rx_ok", "rx_error", "rx_drop"]
    if "mean_effective_snr_db" in df.columns:
        # D-stage5-4: PHY-effective SINR (option A) - the comparable SNR scalar
        # across siso_1x1 / mrt_2tx. Absent in kpi.csv from older runs.
        cols.insert(cols.index("mean_snr_db") + 1, "mean_effective_snr_db")
    df[cols].to_csv(table_path, index=False)

    summary = pd.DataFrame([{
        "n_stas": k["n_stas"],
        "n_bss": k["n_bss"],
        "mean_tput_mbps": k["mean_tput_mbps"],
        "median_tput_mbps": k["median_tput_mbps"],
        "ci95_lo_mbps": k["ci95_tput_mbps"][0],
        "ci95_hi_mbps": k["ci95_tput_mbps"][1],
        "jain_system": k["jain_system"],
        "cell_edge_fraction": k["cell_edge_fraction"],
        "cell_edge_threshold_mbps": k["cell_edge_threshold_mbps"],
        "cell_edge_rate": k["cell_edge_rate"],
        "mean_effective_snr_db": k.get("mean_effective_snr_db"),
    }])
    summary.to_csv(out_dir / "kpi_summary.csv", index=False)
    return table_path


def write_baseline_manifest(out_dir: Path, cfg: dict, topo: dict, sim_config: dict,
                            k: dict) -> None:
    """Rule 8: baseline-level manifest (config copy + git hash + versions + seed)."""
    manifest = {
        "stage": sim_config.get("stage", 6),
        "purpose": f"{topo.get('scenario', 'S1')} KPI run ({topo['variant']}, {sim_config['mimo_mode']})",
        "variant": topo["variant"],
        "seed": topo["seed"],
        "n_aps": topo["n_aps"],
        "n_stas": topo["n_stas"],
        "cell_edge_definition": {
            "rule": "throughput_mbps < CELL_EDGE_FRACTION * median(throughput_mbps)",
            "cell_edge_fraction": CELL_EDGE_FRACTION,
            "note": "documented convention (D-stage6-1); no IEEE cell-edge rate in [0980]",
        },
        "kpis": {
            "mean_tput_mbps": k["mean_tput_mbps"],
            "median_tput_mbps": k["median_tput_mbps"],
            "ci95_tput_mbps": list(k["ci95_tput_mbps"]),
            "jain_system": k["jain_system"],
            "jain_by_bss": {str(b): v for b, v in k["jain_by_bss"].items()},
            "cell_edge_rate": k["cell_edge_rate"],
            "cell_edge_threshold_mbps": k["cell_edge_threshold_mbps"],
            # D-stage5-4 (option A): comparable PHY-effective SINR (NaN for
            # runs whose kpi.csv predates the effective-SINR export).
            "mean_effective_snr_db": k.get("mean_effective_snr_db"),
        },
        "sim_config": sim_config,
        "git_hash": ns3run._git_hash(),
        "package_versions": ns3run._package_versions(),
        "python": sys.version,
        "timestamp_utc": __import__("time").strftime("%Y-%m-%dT%H:%M:%SZ", __import__("time").gmtime()),
    }
    (out_dir / "run_manifest.yaml").write_text(yaml.safe_dump(manifest, sort_keys=False))


def run_baseline(cfg: dict, *, variant: str, seed: int, out_dir: Path, server_url: str,
                 run_s: float = 10.0, traffic_start_s: float = 1.0,
                 data_rate_mbps: float = 600.0, mcs: int = 3, channel: int = 42,
                 channel_width_mhz: int = 80, tx_power_dbm: float = 30.0,
                 noise_figure_db: float = 7.0, run_timeout_s: float = 7200.0,
                 simulation_overrides: dict | None = None,
                 topology_builder=build_scene_and_nodes) -> dict:
    """Full baseline: scene + drop -> simulate -> KPIs -> tables/plots/manifest.

    Returns the KPI dict (see :func:`compute_kpis`).
    """
    # Absolute path: the example CLI requires an absolute --scene path and the
    # scene XML is written inside out_dir (residential.build does not resolve).
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    topo = topology_builder(cfg, out_dir, variant, seed)
    print(f"[baseline] {topo['n_aps']} APs + {topo['n_stas']} STAs "
          f"(variant={variant}, seed={seed})", flush=True)

    sim_config = baseline_config(
        topo, server_url, run_s=run_s, traffic_start_s=traffic_start_s,
        data_rate_mbps=data_rate_mbps, mcs=mcs, channel=channel,
        channel_width_mhz=channel_width_mhz, tx_power_dbm=tx_power_dbm,
        noise_figure_db=noise_figure_db, run_timeout_s=run_timeout_s,
    )
    sim_config.update(simulation_overrides or {})
    sim_dir = out_dir / "sim"
    df = ns3run.simulate(sim_config, sim_dir, seed)
    print(f"[baseline] simulation done: {len(df)} STA KPI rows -> {sim_dir}", flush=True)

    k = compute_kpis(df)
    write_kpi_table(df, k, out_dir)
    plot_cdf_system(k, out_dir / "cdf_throughput.png")
    plot_fairness(k, out_dir / "fairness_jain.png")
    write_baseline_manifest(out_dir, cfg, topo, sim_config, k)

    print(f"[baseline] KPIs: mean={k['mean_tput_mbps']:.2f} Mbps "
          f"median={k['median_tput_mbps']:.2f} "
          f"CI95=[{k['ci95_tput_mbps'][0]:.2f}, {k['ci95_tput_mbps'][1]:.2f}] "
          f"Jain(system)={k['jain_system']:.3f} "
          f"cell-edge(<{k['cell_edge_threshold_mbps']:.1f} Mbps)="
          f"{k['cell_edge_rate']:.1%}", flush=True)
    return k


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--variant", default="mini", choices=("mini", "full"))
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--server-url", default=ns3run.DEFAULT_SERVER_URL)
    p.add_argument("--run-s", type=float, default=10.0)
    p.add_argument("--traffic-start-s", type=float, default=1.0)
    p.add_argument("--data-rate-mbps", type=float, default=600.0)
    p.add_argument("--mcs", type=int, default=3)
    p.add_argument("--channel", type=int, default=42)
    p.add_argument("--channel-width-mhz", type=int, default=80)
    p.add_argument("--tx-power-dbm", type=float, default=30.0)
    p.add_argument("--noise-figure-db", type=float, default=7.0)
    p.add_argument("--run-timeout-s", type=float, default=7200.0,
                   help="ns-3 wall-clock timeout (default 7200 s = 2 h; the 44-node "
                        "multi-BSS run is ~285x real-time, see baseline_config)")
    args = p.parse_args(argv)

    cfg = load_s1_config()
    run_baseline(
        cfg, variant=args.variant, seed=args.seed, out_dir=args.out,
        server_url=args.server_url, run_s=args.run_s,
        traffic_start_s=args.traffic_start_s, data_rate_mbps=args.data_rate_mbps,
        mcs=args.mcs, channel=args.channel, channel_width_mhz=args.channel_width_mhz,
        tx_power_dbm=args.tx_power_dbm, noise_figure_db=args.noise_figure_db,
        run_timeout_s=args.run_timeout_s,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())