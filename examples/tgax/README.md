# TGax S1 Residential

The S1 entry point builds a ray-tracing scene from the S1 scenario YAML,
drops stations using an explicit seed and runs the coupled ns-3
simulation. It uses the [baseline KPI pipeline](tgax/analysis/baseline.py).

## Prerequisites

Use ns-3.40 with this module installed under `contrib/sionna`. Enable
examples in the ns-3 build and build the `ns3sionna-tgax-wifi-sim` target.
Use the Sionna RT Python environment with NumPy, SciPy, pandas, PyYAML,
trimesh and Matplotlib installed.

Run the commands below from `contrib/sionna/examples/tgax` and set
`NS3_ROOT` to the absolute path to the configured ns-3.40 tree.
For the fast live profile, start `python -u ns3sionna_server.py --rt_fast`
in `$NS3_ROOT/contrib/sionna/model/ns3sionna` first. The default endpoint
is `tcp://localhost:5555`.

## Run the two PHY modes

```bash
python -m tgax.analysis.s1 --ns3-root "$NS3_ROOT" \
  --variant mini --profile smoke --phy siso --seed 1 \
  --out results/s1/siso

python -m tgax.analysis.s1 --ns3-root "$NS3_ROOT" \
  --variant mini --profile smoke --phy su-mimo --seed 1 \
  --out results/s1/su-mimo
```

The mini variant has four apartments, one AP per apartment and 40
stations. Both commands generate the same node drop for the same
scenario parameters and seed. `--variant full` selects the full S1
layout. `--profile reference` uses the scenario's configured duration
and the Stage 6 offered load. Full layouts and reference profiles
require substantially more runtime than the mini smoke tests.

The [scenario YAML](config/tgax/s1_residential.yaml) carries the
references to IEEE 802.11-14/0980 and the modeled physical and MAC
parameters. The [entry-point YAML](config/tgax/s1_entrypoint.yaml)
records the smoke duration, offered load and PHY profiles. The example
uses fixed MCS, one common RF channel and equal total transmit power
across PHY modes. The STA-to-BSS index controls the offered traffic
assignment. The smoke profile demonstrates coupled operation.

## Inspect the results

- `sim/kpi.csv` records per-station delivery and throughput.
- `sim/ap_tx_nss.csv` records the NSS from transmitted HE SU PPDUs, with
  the AP node ID and simulation time. Check NSS 1 for SISO and NSS 2
  for the two-stream SU profile.
- The output root contains `kpi_summary.csv`, throughput and fairness
  plots, copies of the input YAML, and `run_manifest.yaml` with the
  seed, topology, executable settings and software versions.
- `sim/ns3_run.log` records the native run. Use a fresh output directory
  for each entry-point invocation.

See also [S2, S3, S4 and S4a](scenarios.md).
