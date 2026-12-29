<img src="doc/img/ns3sionna_logo_small.jpg" alt="ns3sionna logo" width="104" height="103" align="right">

# ns3sionna 2.0

**Ray-traced Wi-Fi simulation and wireless sensing in ns-3.** ns3sionna
connects the IEEE 802.11 stack in [ns-3](https://www.nsnam.org/) to
[NVIDIA Sionna RT](https://nvlabs.github.io/sionna/). It models indoor and
outdoor channels with a [passive reconfigurable intelligent surface (RIS/IRS)](doc/ris.md)
and [moving passive scatterers](doc/passive-objects.md), including animated
pedestrians with optional attached radios.

- **Wi-Fi network research.** Evaluate PHY performance, MAC scheduling and
  application traffic with realistic, scene-specific channels for
  SISO, SU-MIMO and IEEE 802.11ax downlink MU-MIMO.
- **Wireless sensing research.** Use per-subcarrier channel state information
  (CSI) from moving scenes to develop and evaluate sensing applications such
  as micro-Doppler analysis and device-free localization.

[Installation and quick start](doc/quick-start.md) · [Examples](#examples) ·
[MIMO PHY reference](doc/mimo-phy.md) · [RIS/IRS guide](doc/ris.md)

## Architecture

An ns-3 script configures Wi-Fi, traffic, mobility and the ray-tracing scene.
When the propagation cache needs a fresh channel, ns-3 sends a timestamped
request over ZeroMQ with Protobuf. The Python ROUTER dispatches each session
to an isolated Sionna RT worker by default. The worker updates the scene and
returns propagation delay, wideband loss and complex per-antenna CFR. ns-3 uses
these values in the Wi-Fi PHY and can export CSI for analysis. The ROUTER also
serves live telemetry to the dashboard and can restart a failed worker.
[Model and IPC details](doc/sionna-ns3-abstraction.md) ·
[Worker recovery](doc/rt-worker-recovery.md)

![ns-3 exchanges channel requests and CSI with the Python ROUTER, which manages a Sionna RT worker and supplies the web dashboard.](doc/img/architecture.png)

## Quick start

Follow the [installation guide](doc/quick-start.md) to download and extract
`ns-allinone-3.40.tar.bz2`, clone this project under `contrib/sionna`, build
ns-3.40 and set up Sionna RT for CPU or CUDA.

From the ns-3.40 root with the Python environment active, start the ROUTER
with the dashboard enabled:

```bash
python -u contrib/sionna/model/ns3sionna/ns3sionna_router.py \
  --bind tcp://127.0.0.1:5555 --rt-fast --dashboard --dashboard-port 8080
```

Open [the dashboard](http://127.0.0.1:8080). In another terminal at the ns-3.40
root, run the bundled 2×2 SU-MIMO TCP example:

```bash
bash contrib/sionna/examples/example-sumimo-sionna.sh \
  --serverUrl=tcp://127.0.0.1:5555 --antennas=2 --simTime=5 --snr=true
```

The [dashboard](doc/dashboard.md) shows ray-tracing requests, latency, computed
links, path loss and scene positions as the simulation advances. The example
writes throughput and SNR CSVs to `results/example-sumimo-sionna/`.

![Live ns3sionna dashboard showing link metrics and the Munich scene](doc/img/dashboard.png)

## Examples

| Scenario | What to explore |
| --- | --- |
| [SISO, SU-MIMO and downlink MU-MIMO tutorial](doc/tutorial.md) | Compare a single link, a 2×2 link and a four-user downlink scheduler in one scene. |
| [Simple RIS/IRS](examples/example-ris-simple.sh) and [moving MIMO with RIS/IRS](examples/example-ris-advanced.sh) | Configure phase profiles, runtime updates and optional wall reflections. |
| [Attached phone](examples/example-sionna-micro-doppler-attached-phone.sh) | Track a radio attached to an animated person and plot micro-Doppler. |
| [Munich crowd](#munich-crowd) | Simulate five mobile STAs and ten passive pedestrians. Export per-STA CSI and create a micro-Doppler map from AP broadcasts. |
| [TGax residential](examples/tgax/README.md) | Run a generated multi-BSS scene with SISO or 2×2 SU-MIMO. |

### Munich crowd

![Munich example with a rooftop access point, five mobile Wi-Fi stations and ten passive pedestrians](website/assets/munich-crowd-preview.png)

## Model and validation

The [MIMO PHY reference](doc/mimo-phy.md) describes the channel representation,
precoding, detection, SINR/PER mapping and the model's ideal CSI assumptions.
The [detailed specification](doc/mimo-model.md) also covers the configured
HE uplink MU-MIMO path. The [passive-object reference](doc/passive-objects.md)
documents waypoint mobility and attached radio nodes.

- [CPU regression and provenance workflow](doc/provenance-cpu-increment.md)
- [CPU/CUDA backend comparison](doc/r6-backend-completion.md)
- [Example source and launchers](examples)

## Citation

Please cite [*Ns3 meets Sionna: Using Realistic Channels in Network
Simulation*](https://arxiv.org/abs/2412.20524) by Anatolij Zubow, Yannik
Pilz, Sascha Rösler and Falko Dressler. Anatolij Zubow and Sascha Rösler
at TU Berlin are the project contacts.
