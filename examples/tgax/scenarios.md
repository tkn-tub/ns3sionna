# TGax scenarios with ns-3 and Sionna RT

The TGax companion project generates seeded deployments, builds the
ray-tracing scene and runs downlink Wi-Fi traffic through ns3sionna.
Start with [Residential S1](README.md), or select a scenario below.
The scenario files carry parameter-level references to IEEE
802.11-14/0980 and identify the assumptions used for ray tracing.

| Scenario | Deployment | Full co-channel topology |
| --- | --- | ---: |
| [S2](config/tgax/s2_enterprise.yaml) | Enterprise offices | 32 APs, 2,048 STAs |
| [S3](config/tgax/s3_indoor_small_bss.yaml) | Indoor small BSSs, reuse 1 | 19 APs, 570 STAs |
| [S4](config/tgax/s4_outdoor.yaml) | Outdoor large BSS, reuse 1 | 19 APs, 950 STAs |
| [S4a](config/tgax/s4a_outdoor_residential.yaml) | Outdoor cells with residential buildings | 147 APs, 1,750 STAs |

## Run a smoke simulation

Use the [same build and Python dependencies as S1](README.md#prerequisites).
Run from `contrib/sionna/examples/tgax` and pass the server endpoint with
`--server-url` if it differs from the default. For S4a, start the server without
`--rt_fast` so diffuse reflection and diffraction are enabled. Verify the
observed BSSID and throughput independently for the outdoor-to-indoor
station. The S4a smoke profile enables RTS/CTS with a 6 Mbit/s OFDM
control rate to protect unicast exchanges across the shared channel.

```bash
python -m tgax.analysis.scenario s2 --ns3-root "$NS3_ROOT" \
  --variant mini --profile smoke --phy siso --seed 15 \
  --out results/s2-siso

python -m tgax.analysis.scenario s4a --ns3-root "$NS3_ROOT" \
  --variant mini --profile smoke --phy su-mimo --seed 15 \
  --out results/s4a-su-mimo
```

The smoke profile selects two BSSs with one STA each in S2, S3 and S4.
For S4a it selects one link in each of three categories. Indoor stations
use their apartment AP. Outdoor stations follow their seeded association
to an outdoor AP or to an AP inside their source building. The smoke profile
preserves the scene and serving APs. It selects short links and gives
priority to fewer intersected room envelopes for the outdoor-to-indoor
link. The outdoor and indoor representatives come from separate source
cells with the greatest minimum separation from the other selected links.
All three BSSs operate on the same channel. The profile exercises the
three path categories with usable link budgets under concurrent traffic.

The 2×2 SU-MIMO smoke profile uses one dual-polarized VH element at each
endpoint to provide two antenna ports with orthogonal polarizations.
This gives the largely line-of-sight S4 links two usable channels with
fixed MCS. Use `--array-polarization V` to reproduce the vertically
polarized two-element configuration. The co-channel workload uses that
configuration by default. Both profiles record the chosen polarization
in `topology.yaml` and `sim/meta.csv`.

## Prepare a full topology

```bash
python -m tgax.analysis.scenario s3 --variant full --profile cochannel \
  --seed 15 --prepare-only --out results/s3-full-topology
```

The `cochannel` profile retains every AP and STA. The `--prepare-only` flag
writes the topology and configuration copies without starting ns-3.
Full traffic runs require a substantially larger compute and storage
budget than smoke runs.

All four profiles currently share one 80 MHz channel. S2's four-channel
allocation and S3's reuse-3 default require a separate implementation.
S3 uses the reuse-1 alternative defined in the scenario specification.
The runner applies the configured AP power as equal total transmit power
at both endpoints. These integration settings and the smoke workload are
recorded in the [profile YAML](config/tgax/scenario_entrypoint.yaml).

## Read the results

| File | What it records |
| --- | --- |
| `topology.yaml` | Seed, positions, chosen AP for each STA, and S4a link category |
| `sim/associations.csv` | Intended and observed BSSIDs at the end of the run |
| `sim/kpi.csv` | Per-station throughput and PHY counters |
| `sim/ap_tx_nss.csv` | Spatial stream count for transmitted HE SU PPDUs |
| `run_manifest.yaml` | Scenario, seed, simulator settings, Git revision and package versions |

The runner also writes the throughput CDF, Jain fairness plot and KPI
summary table. Use a fresh output directory for each run.
