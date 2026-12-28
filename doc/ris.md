# Reconfigurable intelligent surfaces in ns3sionna

ns3sionna models one passive, one-sided reflecting surface (IRS), a
reflective type of RIS. Sionna RT traces the environment paths. The IRS
model adds cell contributions coherently for each TX/RX antenna port
pair and subcarrier. The Sionna RT settings govern the ordinary paths,
including direct TX–RX propagation and wall reflections that bypass
the surface.

## Set up the examples

Build ns-3.40 with the Sionna module and examples enabled and set up
the Python environment using the [quick start](../README.md#quick-start).
Both examples use the existing native
[`ns3sionna-example-passive-irs`](../examples/example-passive-irs.cc)
target. To build this target from the ns-3 root after configuration, run
`cmake --build cmake-cache --target ns3sionna-example-passive-irs`.

Start the standalone Sionna server from the ns-3 root with the Python
environment active. It supports CPU runs and accepts the examples'
successive sessions. Wait for the server to report its listening endpoint.

```bash
cd contrib/sionna/model/ns3sionna
python -u ns3sionna_server.py --bind tcp://127.0.0.1:5556 --rt_fast
```

In a second terminal, run either example from the ns-3 root. Each
launcher accepts an optional server URL as its first argument. It prints
the path of a fresh results directory under `results/`.

### Simple example · a static SISO link

```bash
bash contrib/sionna/examples/example-ris-simple.sh
```

[`example-ris-simple.sh`](../examples/example-ris-simple.sh) runs the same
two-node link in `simple_room` without an IRS, with two uniformly phased
cells `(0, 0)`, and with phases `(0, π)`. Compare the first-arrival delay
and `wb_loss_db` in the logs, then compare the complex CFR in
`baseline.csv`, `uniform.csv` and `shifted.csv`. The two profiles change
how the IRS field interferes with the environment field. Either profile
can increase or decrease total received power in a given geometry.

### Advanced example · a moving 2×2 link with wall paths

```bash
bash contrib/sionna/examples/example-ris-advanced.sh
```

[`example-ris-advanced.sh`](../examples/example-ris-advanced.sh) uses the
same two-wall scene, 2×2 arrays and RX trajectory in both runs. The RX
moves at 10 m/s. Mode `double` selects the two-sided IRS wall paths.
Mode `all` adds the direct and both one-sided IRS path families.
Normal environment propagation is enabled in both runs.

Each run starts with an IRS profile `(0, 0.7)` radians and changes the
second cell's phase by π at 10 ms. Look-ahead computes three samples
at a time, spaced by 10 ms in this scenario. For a mode named `all`,
inspect these files. The `double` run uses the same suffixes.

| File | CSI sample time | Profile revision |
| --- | ---: | ---: |
| `all.csv.before` | 10 ms, before the update | 0 |
| `all.csv` | 10 ms, after the update | 1 |
| `all.csv.20ms` | 20 ms, from refreshed look-ahead | 1 |
| `all.csv.30ms` | 30 ms, from refreshed look-ahead | 1 |

Compare the runs at the same sample time, revision and port pair. To
isolate the effect of the additional path families on received power,
compare `wb_loss_db`. The complex CFR magnitudes in the CSVs are
normalized. For a deliberate change in focus instead of the preset
phase update, the native example also supports
`--focusTarget=node` and `--focusOffset=<radians>`.

## Configure the surface in ns-3

Before `Start()`, configure the nodes and select copolarized isotropic
`iso/V` transmit and receive arrays. Call `ConfigurePassiveIrs()`
with the panel center in meters, its azimuth, elevation and roll in
degrees, the row and column counts, both cell pitches in meters, the
row-major phase profile in radians and the reflected **power** fraction
in `[0, 1]`.

The front normal is local `+X`. Rows grow along local `+Z` and columns
along local `+Y`, with columns varying fastest. The rotation is
`Rz(azimuth) Ry(-elevation) Rx(roll)`. Both propagation legs must reach
the front of the panel. Panel placement and orientation are fixed
for the simulation.

The default IRS path is `TX → IRS → RX`. To change the selection, call
`ConfigurePassiveIrsPropagation()` after configuring the panel.
Combine the flags with bitwise OR.

| Flag | IRS path |
| --- | --- |
| `IRS_DIRECT` | TX → IRS → RX |
| `IRS_WALL_BEFORE` | TX → wall → IRS → RX |
| `IRS_WALL_AFTER` | TX → IRS → wall → RX |
| `IRS_WALL_BOTH_SIDES` | TX → wall → IRS → wall → RX |

Pass a list of `SionnaHelper::PassiveIrsWall` entries when enabling
wall paths. Each entry describes a finite vertical scene surface by
its center, normal azimuth, width, height and complex copolar **field**
reflection coefficient. Its magnitude is at most one. A wall must
coincide with scene geometry. The two-sided path can use the same wall
twice or two different walls. It considers ordered wall pairs, so
the number of candidate combinations grows quadratically with the
number of configured walls.

## Change profiles during a simulation

- `UpdatePassiveIrsProfile(phases)` applies an explicit profile
  out-of-band at the current simulation time.
- `FocusPassiveIrs(tx, rxNode, offset)` and
  `FocusPassiveIrs(tx, targetPoint, offset)` derive cell phases for the
  direct TX–IRS–target geometry at the current simulation time. Node
  focus uses that node's current position and holds the resulting
  profile until another update. The common phase offset changes
  interference with other paths while preserving the relative cell
  phases.
- `InstallPassiveIrsInBandControl(controllerDevice, delay)` and
  `SendPassiveIrsProfile(senderDevice, destination, phases)` send a
  complete profile over a simulated network device. The switch takes
  effect at successful delivery plus the configured delay. The profile
  must fit the device MTU. The advanced launcher uses the out-of-band
  path. The [in-band example and timing results](irs-stage4.md) show how
  to exercise packet delivery and hardware delay.

The profile revision starts at zero. On activation, the propagation
cache invalidates snapshots from the old revision, including
precomputed look-ahead. Subsequent queries use the current revision
and the receiver's simulated trajectory.

## Interpret exported CSI

`GetPropagationChannelSample(txMobility, rxMobility)` returns the
channel, delay, wideband loss, CSI timestamp and optional IRS profile
revision from the same cache entry. For Wi‑Fi packets that carry IRS
CSI, `IrsCsiMetadataTag` accompanies `CFRTag`.

The examples write one CSV row per frequency offset and port pair.
`real` and `imag` encode the normalized complex CFR, `csi_time_ns`
is the snapshot timestamp, and `irs_revision` is empty for a scene
without an IRS. `delay_ns` is the first arrival rounded to whole
nanoseconds. The native example exports 768 frequency points,
including its guard grid. To recover the absolute CFR, multiply the
complex value by `10^(-wb_loss_db / 20)`. The phase reference is the
first arrival of the link. Align the time references before taking
complex differences between runs with different first arrivals.
See the [MIMO PHY reference](mimo-phy.md#channel-representation-and-power)
for the normalization convention.

The model is scalar and copolarized, with one passive, fixed panel and
specular IRS wall legs. The wall coefficient is specified at the carrier
and held constant over the simulated band. The [Stage 5](irs-stage5.md#validierungsergebnis-auf-ai1)
and [Stage 6](irs-stage6.md#validierungsergebnis-auf-ai1) reports document
analytical and CPU validation of the wall paths. Those reference tests
isolate the IRS by disabling ordinary RT paths.

## Example results on ai1

Both launchers ran on the CPU with `sionna220`, Sionna RT 2.2.0 and
`llvm_ad_mono_polarized`. Normal environment propagation was enabled.

| Static SISO profile | First arrival (ns) | Wideband loss (dB) |
| --- | ---: | ---: |
| No IRS | 5 | 47.200081 |
| Uniform `(0, 0)` | 5 | 47.264686 |
| Shifted `(0, π)` | 5 | 47.196728 |

| Moving 2×2 CSI sample | Revision | First arrival (ns) | Loss `double` (dB) | Loss `all` (dB) |
| --- | ---: | ---: | ---: | ---: |
| 10 ms before the switch | 0 | 6 | 52.313618 | 52.302209 |
| 10 ms after the switch | 1 | 6 | 52.312972 | 52.314456 |
| 20 ms prediction | 1 | 6 | 51.650653 | 51.651639 |
| 30 ms prediction | 1 | 7 | 52.842867 | 52.841462 |

Both moving runs replaced the two remaining old snapshots with three
new ones. Each moving CSV contained 3,072 CFR rows across four port
pairs. The logs and CSV paths are recorded in
`/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F/logs/ris-examples.N85rve/`.

### CUDA comparison

Both launchers also completed on an NVIDIA H100 NVL on ai1 with
`sionna220`, Sionna RT 2.2.0 and Mitsuba `cuda_ad_mono_polarized`.
Compared with the CPU run above, the first-arrival delays, CSI
timestamps, profile revisions and port indices matched in every
exported sample.

| Example | Max. absolute loss difference (dB) | Max. absolute normalized complex CFR difference |
| --- | ---: | ---: |
| Static SISO, all three cases | 4.32 × 10⁻⁶ | 7.70 × 10⁻⁶ |
| Moving 2×2, both path selections | 2.28 × 10⁻⁵ | 2.86 × 10⁻⁵ |

Both CUDA moving runs discarded two old snapshots at 10 ms and
generated a new batch with revision 1. Logs, CSV paths and per-sample
differences are recorded in
`/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F/logs/ris-examples-cuda.N1Xmmr/`.
