# Munich outdoor UDP crowd and micro-Doppler scenario

The scenario uses the bundled Munich geometry. The fixed AP antenna is
at `(24, 16, 26.92) m`, one meter above the roof at that coordinate.
Five people carry Wi-Fi stations and ten people act as moving passive
scatterers. Every person uses the bundled articulated walking mesh.
The shared [layout file](munich-crowd-layout.txt) defines the walking
corridors and speeds. The STA antennas are carried about 1.84 m above ground, just
above the walking meshes, to reduce self-blockage. The layout uses random directions, starts and
speeds from seed 42. The routes were sampled against the Munich
geometry. At 100 ms intervals over the default 20-second simulation,
the smallest sampled distance between pedestrian centers is 1.42 m.
People reverse direction at the ends of their
corridors. The five stations rotate their attachment offsets with the
walking direction.

The AP sends one UDP stream to each STA. Each stream offers 1,000
packets/s with a 32-byte UDP payload by default, including the 12-byte
sequence/timestamp header. The streams start near 1 s with 200 µs
offsets. The simulation runs for 30 s by default. The WLAN uses
Wi-Fi 6 with 80 MHz on channel 42 (5.210 GHz), `IdealWifiManager`,
20 dBm transmit power and a 7 dB receiver noise figure. The P2MP
ray tracer uses a fixed channel coherence time of 1 ms.

The five AP–STA paths span approximately 28–48 m. All 260 sampled
static scene sightlines along the routes (including both attachment
headings) were clear. The free-space SNR at the longest sampled
distance is approximately 27 dB. A local Sionna RT check with all 15
animated meshes, 4,096 samples per source and three interactions
gave a lowest sampled SNR of 28.1 dB over five links and seven
observations from 1 to 29 s. The simulation reports the per-STA
5th percentile and minimum wideband SNR derived from received CSI.
This reference uses transmit power, wideband loss and thermal noise
with the configured noise figure. It describes received frames and
excludes interference. Compare offered and received packet counts to
identify links with reception gaps.

## Run

Build the target from the ns-3 root after enabling examples.

```bash
cmake --build cmake-cache --target ns3sionna-example-munich-crowd
```

With the Sionna environment active, start the ROUTER from the ns-3 root. It uses isolated mobility-checkpoint
recovery by default. Preset 2 enables diffuse scattering.

```bash
mkdir -p results/munich-crowd
NS3SIONNA_PASSIVE_GT_CSV="$PWD/results/munich-crowd/ground-truth.csv" \
  python -u contrib/sionna/model/ns3sionna/ns3sionna_router.py \
    --model-folder contrib/sionna/model/ns3sionna/models \
    --bind tcp://127.0.0.1:5555 --rt-mode 2
```

In a second terminal at the ns-3 root, run the example.

```bash
bash contrib/sionna/examples/example-munich-crowd.sh --simTime=30 --packetSize=32
```

The launcher prints the output directory. It records per-STA received
CSI (`sta-*-csi.csv`), packet counts and SNR (`traffic.log`), and
generates `micro-doppler-map.png` after ns-3 exits. The map uses 64
tones across the 80 MHz grid and five panels, one per STA. Packet receive times are mapped to a 1 ms analysis grid. Packets sharing
one timestamp contribute only one sample. Identical CFRs observed at
different times stay in the series as the observed channel state.
Missing packet observations across gaps longer than 5 ms are masked.
The analysis grid does not imply 1,000 independent CSI estimates/s.
The map shows
Doppler relative to the first arrival used as the phase reference by
Sionna. Packet delivery and new CSI observations can have different
rates. A 30 s run at 1 ms channel coherence with 15 animated meshes
can take substantially longer than 30 s of wall-clock time.

### Measure downlink broadcast CSI

Run the example with `--broadcastCsi=true` to send one AP broadcast UDP
stream at 1,000 packets/s in place of the five unicast streams. The AP
uses HE MCS 0 for group data while `IdealWifiManager` remains installed.
The transmit trace checks the actual HE-SU PPDU and its 80 MHz width.
Broadcast packets start after the one-second association interval.

```bash
bash contrib/sionna/examples/example-munich-crowd.sh --simTime=2 --broadcastCsi=true
```

Only an actual broadcast transmission triggers a fresh P2MP calculation.
The receiver's spectrum-input callback logs the model CSI for that PPDU
and STA before packet decoding. It records the PPDU ID, node ID, transmit
time, CSI snapshot time, and signal arrival time in nanoseconds. The
separate transmit log records PPDU ID, transmit time, width, and mode.
The plotter uses the CSI time and masks gaps based on the actual samples.
The [ai1 broadcast validation](../doc/munich-broadcast-csi.md) checks both
logs, all five receivers, and the resulting map.

### Capture CSI on a 1 ms grid

Add `--periodicCsi=true` to the launcher to sample all five AP–STA channels
at `t = 0, 1, 2, … ms` up to the simulation stop time. The launcher
uses the `sta-*-periodic-csi.csv` traces for the map when they are present.
The packet CSI files and 1,000 packets/s per STA remain available for
comparison. Add `--udpTraffic=false` for a run without UDP traffic.

```bash
bash contrib/sionna/examples/example-munich-crowd.sh --simTime=30 --periodicCsi=true
```

The scheduled capture queries the model's ideal downlink CFR and wideband
loss through the propagation cache. A snapshot from an earlier epoch is
rejected even when it is still within its coherence interval. A P2MP reply
contains all five links at the same simulated time. The capture uses the
shared PHY cache and consumes no simulated Wi-Fi airtime. The plotter
requires identical, consecutive 1 ms grids and performs the Doppler
transform directly on those samples. This removes gaps caused by packet
delivery. For a live measurement, sounding would consume airtime and
the measured CSI would include receiver impairments.

A 30 s run in this mode records 30,000 observations per STA and can
request up to 30,000 downlink ray traces. The [ai1 validation commands](../doc/munich-periodic-csi.md)
exercise the periodic mode without UDP before a full run.

## Preview

The [Cycles render](munich-crowd-preview.png) uses the Munich meshes and
the simulation layout at 5 s. Green marks the fixed rooftop AP, blue
marks each person carrying a STA, and orange marks passive pedestrians.
The image depicts scene geometry and terminal placement. The Sionna
run computes the radio paths, packet delivery and CSI.

The [six-second animation](munich-crowd-animation.mp4) shows the
randomized routes and walking meshes at simulation speed. Regenerate
the image and animation from the ns3sionna module root.

```bash
blender -b --python examples/render-munich-crowd.py -- examples/munich-crowd-preview.png
frames=$(mktemp -d)
blender -b --python examples/render-munich-crowd.py -- "$frames" --animate
ffmpeg -framerate 12 -i "$frames/frame-%04d.png" -c:v libx264 -pix_fmt yuv420p \
  -movflags +faststart examples/munich-crowd-animation.mp4
```

## ai1 smoke test

The 2 s CUDA run used `sionna220`, Sionna RT 2.2.0 and an NVIDIA H100
NVL. Each flow sent 1,000 packets during its one-second traffic interval.

| STA | UDP packets received | CSI-tagged packets | Wideband SNR P05 (dB) |
| --- | ---: | ---: | ---: |
| 1 | 965 | 965 | 30.51 |
| 2 | 954 | 954 | 28.63 |
| 3 | 957 | 957 | 30.28 |
| 4 | 965 | 965 | 30.40 |
| 5 | 949 | 949 | 29.78 |

The smoke-test Doppler map uses a 96 ms window (10.42 Hz bin spacing).
Short windows provide coverage around delivery bursts while leaving
long gaps unplotted. The smoke-test outputs are under
`/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F/ns-3.40/results/munich-crowd.hEGiRk/`
on ai1. The first 30 s run used the standalone server. It stalled during
OptiX compilation and left a partial CSI trace.

## ai1 30 s run with ROUTER recovery

These commands reuse the native executable and Protobuf bindings. They
preserve the first run's CUDA preset, 4096 rays per source and maximum
interaction depth of three. Python 3.12.16 and Sionna RT 2.2.0 were
verified in `sionna220` on the H100. The run records the installed versions
and verifies that CUDA is active.

```bash
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
irs_host=zubow@ai1.tkn.tu-berlin.de
irs_jump=lab00.tkn.tu-berlin.de
COPYFILE_DISABLE=1 tar -cf - \
  model/ns3sionna/{ns3sionna_router.py,ns3sionna_server.py,rt_worker.py,rt_worker_session.py} \
  examples/{example-munich-crowd.sh,plot-munich-crowd-doppler.py} | \
  ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
    "tar -xf - -C '$irs_run/ns-3.40/contrib/sionna'"
ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run'" <<'AI1_MUNICH_ROUTER'
set -euo pipefail
irs_run=$1
cd "$irs_run/ns-3.40"
server="$PWD/contrib/sionna/model/ns3sionna"
logs=$(mktemp -d "$irs_run/logs/munich-crowd-router.XXXXXX")
printf 'Munich ROUTER logs: %s\n' "$logs"
export TMPDIR="$irs_run/tmp" PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$server"
export XDG_CACHE_HOME="$irs_run/cache" DRJIT_CACHE_DIR="$irs_run/cache/drjit"
export MPLBACKEND=Agg MPLCONFIGDIR="$logs/matplotlib" PYTHON=python
export NS3SIONNA_PASSIVE_GT_CSV="$logs/ground-truth.csv"
python --version 2>&1 | tee "$logs/versions.log"
nvidia-smi --query-gpu=index,name,driver_version --format=csv | tee -a "$logs/versions.log"
python "$server/tests/test_imports.py" 2>&1 | tee -a "$logs/versions.log"
grep -Fx 'Mitsuba variant: cuda_ad_mono_polarized' "$logs/versions.log"
python -u "$server/ns3sionna_router.py" --model-folder "$server/models" \
  --bind 'tcp://127.0.0.1:*' --max-sessions 1 --worker-timeout 60 \
  --rt-mode 2 --rt-samples-per-src 4096 --rt-max-depth 3 > "$logs/router.log" 2>&1 &
router_pid=$!
trap 'kill "$router_pid" 2>/dev/null || true; wait "$router_pid" 2>/dev/null || true' EXIT
for ((attempt=0; attempt<60; attempt++)); do
    if grep -q '^Sionna ROUTER ready at ' "$logs/router.log"; then break; fi
    kill -0 "$router_pid"
    sleep 1
done
endpoint=$(sed -n 's/^Sionna ROUTER ready at //p' "$logs/router.log")
test -n "$endpoint"
timeout 21600 bash contrib/sionna/examples/example-munich-crowd.sh \
  "--serverUrl=$endpoint" --simTime=30 --packetSize=32 2>&1 | tee "$logs/launcher.log"
run_dir=$(sed -n 's/^Munich crowd results: //p' "$logs/launcher.log")
test -s "$run_dir/micro-doppler-map.png"
printf 'Mikro-Doppler map: %s\n' "$run_dir/micro-doppler-map.png"
AI1_MUNICH_ROUTER
```
