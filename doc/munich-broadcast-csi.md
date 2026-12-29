# Validate the Munich 1 kHz broadcast on ai1

The test simulates 2 seconds, with UDP broadcast active from 1 to 2 s.
It offers one 32-byte datagram every millisecond. The native code checks
that each recorded broadcast PPDU is HE SU, 80 MHz, and MCS 0. The Python
check joins each receiver row to the actual transmit trace by PPDU ID and
verifies that the CSI timestamp equals the transmit timestamp. It also
reports measured CSI coverage and the 95th-percentile sample interval.

This uses a separate scratch build and keeps the previous Munich run's
files intact. The last `sionna220` run used Python 3.12.16, Sionna RT
2.2.0, Mitsuba 3.9.1, and Dr.Jit 1.5.0 on the H100 NVL. The commands
record the actual versions and check the CUDA backend. The ray budget
is 4096 rays per source with at most three interactions, as in the
previous Munich run.

```bash
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
irs_host=zubow@ai1.tkn.tu-berlin.de
irs_jump=lab00.tkn.tu-berlin.de
remote=(ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host")
test_root=$("${remote[@]}" "set -eu
  test_root=\$(mktemp -d '$irs_run/logs/munich-broadcast.XXXXXX')
  mkdir \"\$test_root/ns-3.40\"
  rsync -a --exclude=/build --exclude=/cmake-cache --exclude=/results \
    --exclude=/.git --exclude='/.lock-ns3*' --exclude=/contrib/sionna \
    '$irs_run/ns-3.40/' \"\$test_root/ns-3.40/\"
  mkdir -p \"\$test_root/ns-3.40/contrib/sionna\"
  rsync -a --exclude=/.git '$irs_run/ns-3.40/contrib/sionna/' \"\$test_root/ns-3.40/contrib/sionna/\"
  printf '%s\\n' \"\$test_root\"" < /dev/null)
printf 'Broadcast CSI test directory: %s\n' "$test_root"
COPYFILE_DISABLE=1 tar -cf - \
  model/sionna-propagation-cache.{cc,h} model/sionna-spectrum-propagation-loss-model.{cc,h} \
  model/ns3sionna/{ns3sionna_router.py,ns3sionna_server.py,rt_worker.py,rt_worker_session.py} \
  test/sionna-test-suite.cc \
  examples/{CMakeLists.txt,example-munich-crowd.cc,example-munich-crowd.sh,munich-crowd-layout.txt,plot-munich-crowd-doppler.py} | \
  "${remote[@]}" "tar -xf - -C '$test_root/ns-3.40/contrib/sionna'"
"${remote[@]}" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run' '$test_root'" <<'AI1_BROADCAST_CSI'
set -euo pipefail
irs_run=$1
test_root=$2
cd "$test_root/ns-3.40"
server="$PWD/contrib/sionna/model/ns3sionna"
export TMPDIR="$irs_run/tmp" PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$server"
export DRJIT_CACHE_DIR="$irs_run/cache/drjit" XDG_CACHE_HOME="$irs_run/cache"
export MPLBACKEND=Agg MPLCONFIGDIR="$test_root/matplotlib" PYTHON=python
export NS3SIONNA_PASSIVE_GT_CSV="$test_root/ground-truth.csv"
python --version 2>&1 | tee "$test_root/versions.log"
cmake --version | tee -a "$test_root/versions.log"
nvidia-smi --query-gpu=index,name,driver_version --format=csv | tee -a "$test_root/versions.log"
./ns3 configure --enable-examples --enable-tests \
  --enable-modules=sionna,wifi,internet,applications,buildings,lte \
  2>&1 | tee "$test_root/configure.log"
cmake --build cmake-cache --parallel 4 --target \
  ns3sionna-example-munich-crowd libsionna-test test-runner \
  2>&1 | tee "$test_root/build.log"
build/utils/*test-runner* --suite=sionna --verbose 2>&1 | tee "$test_root/native-tests.log"
python "$server/tests/test_imports.py" 2>&1 | tee -a "$test_root/versions.log"
grep -Fx 'Mitsuba variant: cuda_ad_mono_polarized' "$test_root/versions.log"
python -u "$server/ns3sionna_router.py" --model-folder "$server/models" \
  --bind 'tcp://127.0.0.1:*' --max-sessions 1 --worker-timeout 60 \
  --rt-mode 2 --rt-samples-per-src 4096 --rt-max-depth 3 > "$test_root/router.log" 2>&1 &
router_pid=$!
trap 'kill "$router_pid" 2>/dev/null || true; wait "$router_pid" 2>/dev/null || true' EXIT
for ((attempt=0; attempt<60; attempt++)); do
    if grep -q '^Sionna ROUTER ready at ' "$test_root/router.log"; then break; fi
    kill -0 "$router_pid"
    sleep 1
done
endpoint=$(sed -n 's/^Sionna ROUTER ready at //p' "$test_root/router.log")
test -n "$endpoint"
timeout 3600 bash contrib/sionna/examples/example-munich-crowd.sh \
  "--serverUrl=$endpoint" --simTime=2 --broadcastCsi=true --packetSize=32 \
  2>&1 | tee "$test_root/launcher.log"
result=$(sed -n 's/^Munich crowd results: //p' "$test_root/launcher.log")
python - "$result" <<'PY'
from csv import DictReader
from pathlib import Path
import re
import sys

import numpy as np

result = Path(sys.argv[1])
with (result / "broadcast-ppdus.csv").open() as stream:
    broadcasts = list(DictReader(stream))
tx_times = {row["ppdu_id"]: int(row["tx_time_ns"]) for row in broadcasts}
traffic_log = (result / "traffic.log").read_text()
assert "Broadcast UDP: 1000 offered," in traffic_log
assert 950 <= len(tx_times) == len(broadcasts) <= 1000
assert all(row["width_mhz"] == "80" and row["mode"] == "HeMcs0" for row in broadcasts)
tx_gaps_ms = np.diff(list(tx_times.values())) / 1e6
print(f"AP: {len(tx_times)} PPDUs, p95 actual TX interval {np.quantile(tx_gaps_ms, .95):.3f} ms")
seen_receivers = set()
for station in range(1, 6):
    with (result / f"sta-{station}-broadcast-csi.csv").open() as stream:
        rows = list(DictReader(stream))
    ids = {row["rx_node_id"] for row in rows}
    assert len(ids) == 1 and not seen_receivers.intersection(ids)
    seen_receivers.update(ids)
    assert len({row["ppdu_id"] for row in rows}) == len(rows) >= 0.95 * len(tx_times)
    for row in rows:
        tx = tx_times[row["ppdu_id"]]
        assert tx == int(row["tx_time_ns"]) == int(row["csi_time_ns"]) <= int(row["rx_time_ns"])
    gaps_ms = np.diff([int(row["csi_time_ns"]) for row in rows]) / 1e6
    assert np.all(gaps_ms > 0)
    print(f"STA {station}: {len(rows)}/{len(tx_times)} CSI samples, p95 interval {np.quantile(gaps_ms, .95):.3f} ms")
windows = re.findall(r"STA \d: (\d+)/(\d+) usable Doppler windows", (result / "doppler.log").read_text())
assert len(windows) == 5 and all(int(valid) > 0 for valid, _ in windows)
assert (result / "micro-doppler-map.png").stat().st_size > 0
print(f"Validated broadcast measurement: {result}")
PY
AI1_BROADCAST_CSI
```

## Result on ai1

The native `sionna` suite passed. The H100 run offered and transmitted
1,000 broadcast PPDUs, all at HE MCS 0 over 80 MHz. Every STA logged
1,000 CSI samples and received 1,000 UDP payloads. Each CSI timestamp
matched its PPDU's actual transmit timestamp. The 95th-percentile sample
interval was 1.001 ms, and the maximum was 1.395 ms. All eight 512 ms
Doppler windows per STA were usable. The worker did not restart.

The run directory on ai1 is
`/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F/logs/munich-broadcast.4SVE6N/ns-3.40/results/munich-crowd.SW28Lq/`.

## Detached 30 s run on ai1

Reuse the validated native build and Python sources from the 2 s test.
The association interval occupies the first simulated second, followed by
29 s of offered 1 kHz broadcast traffic. The detached job stores its PID,
status, and logs in a fresh directory. On success, `result-dir.txt` points
to the finished PPDU log, per-STA CSI traces, traffic summary, and map.

```bash
ssh -J lab00.tkn.tu-berlin.de -o BatchMode=yes -o ConnectTimeout=8 \
  zubow@ai1.tkn.tu-berlin.de 'bash -s' <<'AI1_BROADCAST_BACKGROUND'
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
validated="$irs_run/logs/munich-broadcast.4SVE6N"
logs=$(mktemp -d "$irs_run/logs/munich-broadcast-full.XXXXXX")
cat > "$logs/run.sh" <<'RUN_BROADCAST'
set -euo pipefail
irs_run=$1
validated=$2
logs=$3
cd "$validated/ns-3.40"
server="$PWD/contrib/sionna/model/ns3sionna"
export TMPDIR="$irs_run/tmp" PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$server"
export DRJIT_CACHE_DIR="$irs_run/cache/drjit" XDG_CACHE_HOME="$irs_run/cache"
export MPLBACKEND=Agg MPLCONFIGDIR="$logs/matplotlib" PYTHON=python
export NS3SIONNA_PASSIVE_GT_CSV="$logs/ground-truth.csv"
finish() {
    status=$?
    if test -n "${router_pid:-}"; then
        kill "$router_pid" 2>/dev/null || true
        wait "$router_pid" 2>/dev/null || true
    fi
    printf '%s\n' "$status" > "$logs/exit-status"
}
trap finish EXIT
python --version 2>&1 | tee "$logs/versions.log"
nvidia-smi --query-gpu=index,name,driver_version --format=csv | tee -a "$logs/versions.log"
python "$server/tests/test_imports.py" 2>&1 | tee -a "$logs/versions.log"
grep -Fx 'Mitsuba variant: cuda_ad_mono_polarized' "$logs/versions.log"
python -u "$server/ns3sionna_router.py" --model-folder "$server/models" \
  --bind 'tcp://127.0.0.1:*' --max-sessions 1 --worker-timeout 60 \
  --rt-mode 2 --rt-samples-per-src 4096 --rt-max-depth 3 > "$logs/router.log" 2>&1 &
router_pid=$!
for ((attempt=0; attempt<60; attempt++)); do
    if grep -q '^Sionna ROUTER ready at ' "$logs/router.log"; then break; fi
    kill -0 "$router_pid"
    sleep 1
done
endpoint=$(sed -n 's/^Sionna ROUTER ready at //p' "$logs/router.log")
test -n "$endpoint"
bash contrib/sionna/examples/example-munich-crowd.sh \
  "--serverUrl=$endpoint" --simTime=30 --broadcastCsi=true --packetSize=32 \
  2>&1 | tee "$logs/launcher.log"
result=$(sed -n 's/^Munich crowd results: //p' "$logs/launcher.log")
test -s "$result/micro-doppler-map.png"
printf '%s\n' "$result" > "$logs/result-dir.txt"
RUN_BROADCAST
nohup env TMPDIR="$irs_run/tmp" /home/ccs/zubow/miniconda3/bin/conda run \
  -n sionna220 --no-capture-output bash "$logs/run.sh" "$irs_run" "$validated" "$logs" \
  </dev/null > "$logs/job.log" 2>&1 &
pid=$!
printf '%s\n' "$pid" > "$logs/job.pid"
printf 'Background job PID: %s\nBackground job logs: %s\n' "$pid" "$logs"
AI1_BROADCAST_BACKGROUND
```
