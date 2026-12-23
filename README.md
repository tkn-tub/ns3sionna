# ns3sionna 2.0

**Ray-traced Wi-Fi simulation in ns-3.** ns3sionna connects the IEEE 802.11
stack in [ns-3](https://www.nsnam.org/) to [NVIDIA Sionna RT](https://nvlabs.github.io/sionna/).
It supports SISO, single-user MIMO and IEEE 802.11ax downlink multi-user MIMO
in indoor and outdoor scenes.

[Quick start](#quick-start) · [Examples](#examples) · [Live tutorial](doc/tutorial.md) · [MIMO PHY reference](doc/mimo-phy.md)

## Quick start

### Build the ns-3 module

Use Linux with **ns-3.40**, a C++ compiler, CMake, Ninja, ZeroMQ and its C++
headers, Protocol Buffers and its compiler, pkg-config, and patch. Place the
ns3sionna 2.0 checkout under `contrib/sionna` in the ns-3.40 source tree. Run
from the ns-3.40 root:

```bash
./ns3 configure --enable-examples --enable-tests \
  --enable-modules=sionna,wifi,internet,applications,buildings,lte
cmake --build cmake-cache -j 4
```

Configuration applies or verifies the [ns-3.40 patches](patches) and
generates the C++ and Python Protobuf bindings.

### Set up the Python server

Use Python 3.11 or newer. The server requirements pin Sionna and Sionna RT
**2.2.0**, PyTorch **2.9.1**, Mitsuba **3.9.1**, and Dr.Jit **1.5.0**. From the
same ns-3.40 root:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r contrib/sionna/model/ns3sionna/requirements.txt
python contrib/sionna/model/ns3sionna/tests/test_imports.py
```

The import check reports the selected Mitsuba variant. For CPU-only
execution, install [requirements_cpuonly.txt](model/ns3sionna/requirements_cpuonly.txt)
for the PyTorch CPU wheel and use Mitsuba's LLVM backend. For live CUDA
runs, check for `cuda_ad_mono_polarized` and use a compatible NVIDIA driver.
[Docker](docker/docker_howto.md) · [Singularity](singularity/singularity_howto.md)

## Examples

### Verify the build without a ray-tracing server

These deterministic examples run from the ns-3.40 root. They use synthetic
channels and explicitly supply the EESM parameter.

```bash
./ns3 run --no-build "ns3_wifi_sumimo_minimal --mcs=5 --referenceSnrDb=20 --packetSize=1200 --eesmBetaLinear=2"
./ns3 run --no-build "ns3_wifi_mumimo --eesmBetaLinear=2 --rzfAlpha=0.25 --verify=1"
```

The SU example prints `validation=PASS`. The MU example prints
`validation=passed` after checking downlink results and the explicitly
configured uplink receive path.

### Run a live 2×2 SU-MIMO link

In a terminal with the Python environment activated, start the server:

```bash
cd contrib/sionna/model/ns3sionna
python -u ns3sionna_server.py --rt_fast
```

Wait for `Sionna server socket ready`. From the ns-3.40 root in a second
terminal, run:

```bash
bash contrib/sionna/examples/example-sumimo-sionna.sh --antennas=2 --simTime=2 --snr=true
```

The example runs TCP over the bundled `simple_room` scene. It prints mean
goodput and writes throughput and SNR CSVs to
`results/example-sumimo-sionna/`. The server listens on port 5555.
The [live tutorial](doc/tutorial.md) builds on this example and runs SISO,
2×2 SU-MIMO and four-user DL MU-MIMO in the same scene. The
[DL MU experiment guide](examples/performance-sionna-mumimo-monolith.md)
covers the scheduler, experiment options and the optional external
apartment scene.

### Share a server across ns-3 processes

The experimental ROUTER entry point gives each connected client its
own scene, antenna configuration, mobility and random state. Start it
from the module's `model/ns3sionna` directory:

```bash
python -u ns3sionna_router.py --bind tcp://127.0.0.1:5556 --rt-fast
```

Pass `--serverUrl=tcp://127.0.0.1:5556` to each live example that exposes
`serverUrl`, such as `example-sumimo-sionna.sh`.
The shared endpoint handles one ray-tracing request at a time.
The [TGax dashboard guide](https://git.tu-berlin.de/azubow/tgax-sim/-/blob/stage17-done/docs/ROUTER_DASHBOARD.md)
describes the optional patched dashboard and its session selector.

## MIMO PHY abstraction

Sionna RT computes propagation delay, wideband path loss and complex
channel matrices across subcarriers. ns-3 uses the matrices for precoding,
spatial detection and SINR calculation. The default HE mapping averages
uncoded bit-error probabilities over data tones and streams, converts
the average to an effective SINR, and uses the ns-3 Wi-Fi error model to
evaluate packet reception. The PHY handles interference from other
transmissions as a scalar contribution after spatial detection.

| Mode | Supported path |
| --- | --- |
| SISO | HE bit-error averaging or the legacy scalar mode |
| SU spatial multiplexing | Open loop or fixed precoding with linear MMSE detection |
| SU beamforming | MRT or SVD, with configuration-dependent CSI feedback and spatial power allocation |
| HE downlink MU-MIMO | Helper-installed AP scheduler, joint precoding and per-user reception on a shared full-band resource unit |
| HE uplink MU-MIMO | Joint ZF/MMSE detection and an HE-TB receive adapter for explicitly configured trigger exchanges |

The model assumes perfect receiver CSI and ideal synchronization. The
[MIMO PHY reference](doc/mimo-phy.md) covers the channel representation,
the SINR/PER calculation, and the limits of scheduling, feedback and
sounding. [Detailed MIMO API examples](doc/context7.md)

## TGax evaluation scenarios

The companion TGax project generates seeded deployments and couples the
resulting ray-tracing scenes to ns-3. Its entry points support fixed-MCS
SISO and 2×2 SU spatial multiplexing and export per-station throughput
and the transmitted spatial stream counts.

- [S1 Residential](https://git.tu-berlin.de/azubow/tgax-sim/-/blob/stage14-done/docs/S1_ENTRYPOINT.md)
- [S2 Enterprise, S3 Indoor Small BSS, S4 Outdoor Large BSS and S4a Outdoor/Residential](https://git.tu-berlin.de/azubow/tgax-sim/-/blob/stage15-done/docs/TGAX_SCENARIOS.md)

## Validation and citation

- [CPU regression and provenance workflow](doc/provenance-cpu-increment.md)
- [CPU/CUDA backend comparison](doc/r6-backend-completion.md)
- [Complete model specification and derivations](ns3sionna_mimo_model.md)
- [Example source and launchers](examples)

Please cite [*Ns3 meets Sionna: Using Realistic Channels in Network
Simulation*](https://arxiv.org/abs/2412.20524) by Anatolij Zubow, Yannik
Pilz, Sascha Roesler and Falko Dressler. Anatolij Zubow and Sascha Roesler
at TU Berlin are the project contacts.
