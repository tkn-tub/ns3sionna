# RT worker recovery prototype

By default, the ROUTER runs one spawned process per session. It keeps
a mobility checkpoint for position-based P2P, P2MP and lookahead and uses
request replay for other sessions. This applies to CPU and CUDA, to dashboard
runs, and to startup presets selected with `--rt-mode`. Only the worker
initializes the RT backend. Start from `model/ns3sionna` with
`python -u ns3sionna_router.py --rt-mode 2`.

Use `--worker-timeout` and `--worker-journal-bytes` to cap each
response wait and each session's saved state. Explicitly select
`--in-process` for direct RT or `--replay` for request-journal
recovery. Recognized OptiX/CUDA runtime errors, worker exits and
timeouts trigger a fresh worker and one retry.

In `--replay` mode, the parent retains the successful SimInit and subsequent successful channel
requests. On worker loss it starts a fresh process, replays that journal in
order, discards replay responses and retries the in-flight request once. On
failed recovery the session is closed and the ROUTER returns an error ACK.
Journal capacity is bounded and replay cost grows with session length. The
journal is lost if the supervisor exits, and this prototype checkpoints no ns-3
state. Replay assumes deterministic request handling with unchanged scene
assets and software. A device-wide failure can still prevent recovery. The ns-3
client timeout must allow the initial attempt, replay and retry.

Run the synthetic worker tests from the repository root:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=model/ns3sionna \
  python -m unittest discover -s model/ns3sionna/tests -p test_rt_worker.py -v
```

## Static checkpoint

Use `--static-checkpoint` for constant-position nodes
with explicit position-based P2P or P2MP. The checkpoint consists of the
accepted SimInit. The replacement worker reloads the scene and reconstructs
the fixed nodes, arrays and RT seed. Channel calculations take their timestamp
from the request and do not need previous CFR requests in this mode.
The general replay path remains available for other sessions.

`model/ns3sionna/tests/check_static_checkpoint.py` compares serialized CFR
responses at three times on the CUDA backend. At the middle request the
fault-injected worker computes CFR and exits before returning it. The test
requires one restart and checks responses before, during and after recovery. The
absolute limits are 1e-6 per complex CFR coefficient and 1e-6 dB for
wideband loss, based on the CUDA and LLVM measurements for this fixture.
All remaining fields are compared exactly. This tests the isolated session adapter. A running ns-3 client and
device-wide CUDA failures are separate integration cases.

## Mobility and lookahead checkpoint

The default `--mobility-checkpoint` mode supports position-based P2P, P2MP or
lookahead. After a successful CFR calculation, the worker sends the response
and a snapshot of the committed clock, node mobility models (including
bounded histories and per-node random generators) and NumPy's legacy RNG state.
The supervisor keeps the latest snapshot in RAM. On restart it sends SimInit,
restores the snapshot and retries only the interrupted request.

Lookahead uses temporary prediction clones and restores committed motion
before the snapshot is taken. Forecasts from completed requests remain with
the ns-3 client. The worker does not need to reconstruct or rerun those
forecasts. Temporary radio objects are rebuilt from the next request.
Snapshot copying and serialization add per-response overhead. The private
local IPC link to the spawned worker is the only path for serialized
Python checkpoint data.

## Passive objects

Passive objects use mobility checkpoints in the classic position-based
P2P/P2MP path. SimInit rebuilds the scene and animation assets.
The checkpoint restores each object's waypoint state and last heading.
Gait phase is derived from the distance along the restored waypoint
route. The existing radio-node checkpoint carries attached node poses.

The worker records the last acknowledged byte offset of the
ground-truth CSV. A replacement worker reopens the existing file,
truncates rows from the interrupted request and appends the regenerated
rows. For concurrent passive-object runs, start one ROUTER per run with a
distinct endpoint and `NS3SIONNA_PASSIVE_GT_CSV` path. A file lock rejects
concurrent writers to one path.

The CPU regression injects an OptiX error after a CSI request has
already written ground truth. It verifies one restart through
`SessionRouter` and compares the ground-truth rows, link metadata and
CFR with an uninterrupted run. Ground truth and metadata must match
exactly. The CFR comparison uses `rtol=1e-4` and `atol=1e-5` for each
real and imaginary component. The fixture includes a waypoint pause
with a nonzero attachment heading.

The local run passed 71 Python tests, including the passive-object
regression, worker and dashboard tests, and two IRS recovery tests.
It used Sionna RT 2.2.0, Mitsuba 3.9.1, Dr.Jit 1.5.0 and the
`llvm_ad_mono_polarized` CPU backend.

### Passive-object recovery test on ai1

The recovery change only affects Python. Use the existing generated
bindings, with no C++ build or package installation. The existing
`sionna220` environment was previously measured with Python 3.12.16,
Sionna RT 2.2.0, Mitsuba 3.9.1 and Dr.Jit 1.5.0. These commands log
the installed versions and verify the actual CUDA backend before
running the fault-injection test on the GPU.

```bash
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
irs_host=zubow@ai1.tkn.tu-berlin.de
irs_jump=lab00.tkn.tu-berlin.de
COPYFILE_DISABLE=1 tar -cf - \
  model/ns3sionna/{ns3sionna_router.py,ns3sionna_server.py,rt_worker.py,rt_worker_session.py} \
  model/ns3sionna/tests/{test_passive_objects.py,test_rt_worker.py,test_router_dashboard_hooks.py} | \
  ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
    "tar -xf - -C '$irs_run/ns-3.40/contrib/sionna'"
ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run'" <<'AI1_RECOVERY'
set -euo pipefail
irs_run=$1
cd "$irs_run/ns-3.40"
server="$PWD/contrib/sionna/model/ns3sionna"
logs=$(mktemp -d "$irs_run/logs/passive-recovery.XXXXXX")
printf 'Recovery logs: %s\n' "$logs"
export TMPDIR="$irs_run/tmp" PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$server:$server/tests"
export XDG_CACHE_HOME="$irs_run/cache" DRJIT_CACHE_DIR="$irs_run/cache/drjit"
export MPLBACKEND=Agg MPLCONFIGDIR="$logs/matplotlib"
python --version 2>&1 | tee "$logs/versions.log"
nvidia-smi --query-gpu=index,name,driver_version --format=csv | tee -a "$logs/versions.log"
python "$server/tests/test_imports.py" 2>&1 | tee -a "$logs/versions.log"
grep -Fx 'Mitsuba variant: cuda_ad_mono_polarized' "$logs/versions.log"
CUDA_VISIBLE_DEVICES='' python -m unittest -v \
  test_passive_objects test_rt_worker test_router_dashboard_hooks \
  2>&1 | tee "$logs/cpu.log"
python -m unittest -v test_passive_objects.PassiveRecoveryTest \
  2>&1 | tee "$logs/cuda.log"
AI1_RECOVERY
```

The ai1 run passed 69 CPU tests and the CUDA fault-injection test on the
H100 NVL. At 1.5 s, the test injected an OptiX exception after the worker
wrote the unacknowledged ground-truth rows. On both backends exactly one
replacement worker restored the checkpoint, recomputed CSI at 1.5 s and
served the subsequent 2.2 s request. The six ground-truth rows and link
metadata matched the control run exactly. CFR and wideband loss passed
the numeric comparisons. Logs are under
`/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F/logs/passive-recovery.ARGbcz/`.

## Validated runs on ai1

The native ns-3.40 client was built from ns3sionna
`f370061e37bf6eb1c4a9730f0aeba10a548e0381`. The prototype used Python
3.12.16, Sionna RT 2.2.0, Mitsuba 3.9.1 and the H100 CUDA backend.

- Static P2P recovered after one injected worker exit. The CUDA and LLVM
  controls exhibited small numerical differences. The fixture uses an
  absolute complex CFR tolerance of 1e-6 and an absolute wideband loss
  tolerance of 1e-6 dB. The remaining fields are compared exactly.
- Moving P2MP and four-step lookahead matched their controls within those
  limits. In both tests the worker computed requests at 1, 2, 2 and 3 ms.
  The second computation at 2 ms followed the single injected exit.
- The native Munich example completed a two-second simulation with a moving
  station. The test capped the client-delegated lookahead depth at four.
  A worker exit was injected after computing the four-step request at
  1,623,100,126 ns and before sending its response. The replacement worker
  retried that request, then computed four later requests. None of the 14
  prior CFR requests was repeated. ns-3 received two 1024-byte UDP packets
  after recovery and closed the session normally.

The native logs and worker trace are in
`/scratch/zubow/ns3sionna-2.0/native-mobility-build/live-lookahead/` on ai1.

## Steady-state checkpoint overhead

Six paired runs on the ai1 H100 compared an isolated worker with request
journaling against an isolated worker with mobility checkpointing, using
prototype commit `d4d3b4d`. The two-second native Munich simulation used a
moving station, seed 1 and four lookahead steps. Run order alternated within
the pairs. No worker exit was injected. Every run completed 19 CFR requests
and delivered five UDP packets totaling 5,120 bytes.

| Metric | Request journal | Mobility checkpoint |
| --- | ---: | ---: |
| Median ns-3 wall time | 4.91 s | 4.79 s |
| Median of per-run median CFR latencies | 67.58 ms | 68.36 ms |
| Serialized checkpoint size | — | 6,159 B median, 8,103 B maximum |

The median paired increase in per-run median CFR latency was 0.37 ms
(range −1.97 to +4.93 ms). As a sensitivity check, excluding the first pair
increased that estimate to 1.29 ms. The first journal run took 17.26 s.
The median paired wall-time difference was −0.11 s across all pairs and
+0.19 s across pairs 2–6. This small, variable sample does not establish a
steady-state wall-time penalty or a recovery-time estimate.

Raw summaries and per-request timing traces are on ai1 under
`/scratch/zubow/ns3sionna-2.0/checkpoint-overhead-d4d3b4d/`.
See `results.json` for the 12 run summaries and `pair-*/cfr-latency.jsonl`
for request latencies and checkpoint sizes.
