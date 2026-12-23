"""Run the TGax Residential S1 scene and the coupled Wi-Fi baseline."""
import argparse
from pathlib import Path
import shutil

from tgax import config
from tgax.analysis import baseline
from tgax.ns3 import run

ROOT = Path(__file__).resolve().parents[2]
PROFILE = ROOT / "config/tgax/s1_entrypoint.yaml"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "config/tgax/s1_residential.yaml")
    parser.add_argument("--variant", choices=("mini", "full"), default="mini")
    parser.add_argument("--phy", choices=("siso", "su-mimo"), required=True)
    parser.add_argument("--profile", choices=("smoke", "reference"), default="smoke")
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--ns3-root", type=Path)
    parser.add_argument("--server-url", default=run.DEFAULT_SERVER_URL)
    args = parser.parse_args(argv)
    scenario = config.load(args.config)
    defaults = config.load(PROFILE)
    profile = defaults[args.profile]
    radio = defaults[args.phy]
    args.out.mkdir(parents=True, exist_ok=False)
    shutil.copyfile(args.config, args.out / "scenario.yaml")
    shutil.copyfile(PROFILE, args.out / "entrypoint.yaml")
    return baseline.run_baseline(
        scenario, variant=args.variant, seed=args.seed, out_dir=args.out,
        server_url=args.server_url,
        run_s=profile.get("duration_s", scenario["sim"]["duration_s"])["value"],
        traffic_start_s=scenario["sim"]["warmup_s"]["value"],
        data_rate_mbps=profile["offered_rate_mbps"]["value"],
        mcs=scenario["phy"]["mcs"]["value"],
        channel=defaults["channel"]["number"]["value"],
        channel_width_mhz=scenario["phy"]["bandwidth_mhz"]["value"],
        tx_power_dbm=defaults["channel"]["total_tx_power_dbm"]["value"],
        noise_figure_db=scenario["phy"]["noise_figure_db"]["value"],
        simulation_overrides={
            "stage": 14,
            "ns3_root": str(args.ns3_root.resolve()) if args.ns3_root else None,
            "mimo_mode": radio["mode"]["value"],
            "ap_antennas": radio["antennas"]["value"],
            "sta_antennas": radio["antennas"]["value"],
        },
    )


if __name__ == "__main__":
    main()
