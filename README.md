# ns3sionna 2.0

ns3sionna couples [NVIDIA Sionna RT](https://nvlabs.github.io/sionna/) with
[ns-3](https://www.nsnam.org/) for Wi-Fi network simulation in ray-traced
scenes. It supports antenna arrays, single-user MIMO and IEEE 802.11ax
downlink multi-user MIMO.

## Quick start

Use Linux with ns-3.40, a C++ compiler, CMake, Ninja, ZeroMQ and its C++
headers, Protocol Buffers and its compiler, pkg-config, and patch. The
Python server uses Sionna and Sionna RT 2.2.0, PyTorch 2.9.1, Mitsuba 3.9.1
and Dr.Jit 1.5.0. Use Python 3.11 or newer. The CPU profile selects the
PyTorch CPU wheel and the Mitsuba LLVM backend. Live CUDA runs require a
usable NVIDIA driver and the Mitsuba CUDA backend.

Place this version of the repository at `contrib/sionna` in an ns-3.40
source tree. From the ns-3.40 root:

```bash
./ns3 configure --enable-examples --enable-tests \
  --enable-modules=sionna,wifi,internet,applications,buildings,lte
cmake --build cmake-cache -j 4
```

Configuration applies or verifies the six patches under [patches](patches)
and generates the C++ and Python Protobuf bindings. For a separate Python
environment, run these commands from the ns-3.40 root:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r contrib/sionna/model/ns3sionna/requirements.txt
python contrib/sionna/model/ns3sionna/tests/test_imports.py
```

For a CPU-only installation, use
[requirements_cpuonly.txt](model/ns3sionna/requirements_cpuonly.txt). The
import check reports the selected Mitsuba variant. See the [Docker guide](docker/docker_howto.md)
and [Singularity guide](singularity/singularity_howto.md) for container workflows.

## MIMO PHY abstraction

Sionna RT supplies propagation delay, wideband path loss and a complex
channel matrix for each subcarrier. ns-3 uses these matrices for precoding,
spatial detection and SINR calculation. The default HE mapping averages
uncoded bit-error probabilities over data tones and streams, then maps the
average back to an effective SINR. ns-3 uses its Wi-Fi error model to
evaluate packet reception. The spectrum channel also models interference
from other transmissions.

| Mode | Integration |
| --- | --- |
| SISO | HE bit-error averaging or the legacy scalar mode |
| SU spatial multiplexing | Open loop or fixed precoding with linear MMSE detection |
| SU beamforming | MRT or SVD, with configuration-dependent CSI feedback and spatial power allocation |
| HE downlink MU-MIMO | Helper-installed AP scheduler, joint precoding and per-user reception |
| HE uplink MU-MIMO | Joint ZF/MMSE detection and an HE-TB receive adapter for explicitly configured trigger exchanges |

The model assumes perfect receiver CSI and ideal synchronization. Its
downlink MU scheduler uses a shared full-band resource unit. Uplink MU
requires explicit trigger setup. The reference explains array, feedback,
sounding and interference limits. [MIMO PHY reference](doc/mimo-phy.md)

## Examples
Follow the [live SISO to DL MU-MIMO tutorial](doc/tutorial.md) for a guided
run, configuration fragments and output checks.

Run the synthetic examples from the ns-3.40 root. They use deterministic
channel matrices and run without a Sionna server:

```bash
./ns3 run --no-build "ns3_wifi_sumimo_minimal --mcs=5 --referenceSnrDb=20 --packetSize=1200 --eesmBetaLinear=2"
./ns3 run --no-build "ns3_wifi_mumimo --eesmBetaLinear=2 --rzfAlpha=0.25 --verify=1"
```

The SU example prints `validation=PASS`. The MU example prints
`validation=passed` after checking downlink results and the explicitly
configured uplink receive path. These synthetic tests supply their EESM
beta explicitly.

For a live 2×2 SU-MIMO link, start the server in a terminal with the Python
environment activated:

```bash
cd contrib/sionna/model/ns3sionna
python ns3sionna_server.py --rt_fast
```

From the ns-3.40 root in another terminal:

```bash
bash contrib/sionna/examples/example-sumimo-sionna.sh --antennas=2 --simTime=2 --snr=true
```

The client prints mean TCP goodput and writes throughput and SNR CSVs
under `results/example-sumimo-sionna/`. The server listens on port 5555.
The live downlink MU runner also reports per-station goodput and MU PPDU
counts. Its apartment preset requires an apartment scene supplied by the
user. See the [DL MU experiment guide](examples/performance-sionna-mumimo-monolith.md).

## TGax Residential S1

The companion TGax project generates an IEEE 802.11ax Residential S1
scene and runs it against this ns3sionna module. Its S1 entry point
supports SISO and 2×2 SU spatial multiplexing with fixed MCS. The
instructions cover the mini and full layouts, seeds, YAML configuration
and checks for packet delivery and spatial streams.
[Run the S1 scenario](https://git.tu-berlin.de/azubow/tgax-sim/-/blob/stage14-s1-integration/docs/S1_ENTRYPOINT.md)

## Validation and further reading

- [Examples and launchers](examples)
- [Complete model specification and equations](ns3sionna_mimo_model.md)
- [CPU regression and provenance workflow](doc/provenance-cpu-increment.md)
- [CPU/CUDA backend comparison](doc/r6-backend-completion.md)
- [Detailed MIMO API examples](doc/context7.md)

To cite ns3sionna, use [*Ns3 meets Sionna: Using Realistic Channels in Network
Simulation*](https://arxiv.org/abs/2412.20524). Contact Anatolij Zubow or Sascha
Roesler at TU Berlin for project questions.
