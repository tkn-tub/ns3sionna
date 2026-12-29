# Validate 1 ms CSI capture in Munich on ai1

This test uses the Munich scene with 15 moving people and five AP–STA
links. It samples 600 epochs from 0 to 599 ms without any UDP packets.
The native unit test separately checks that two epochs use only two
P2MP requests, including the instant at which the previous cache entry
is still valid. The live test checks that all five traces share the
complete time grid, all Doppler windows are usable, and there is a PNG.

The build uses a separate copy of the scratch source tree while the
previous Munich job is running. No packages are installed. The previous
`sionna220` run used Python 3.12.16, Sionna RT 2.2.0, Mitsuba 3.9.1,
Dr.Jit 1.5.0, and the H100 NVL CUDA backend. The test records the actual
installed versions and uses preset 2 with 4096 rays per source and three
interactions, as in the previous Munich run.

```bash
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
irs_host=zubow@ai1.tkn.tu-berlin.de
irs_jump=lab00.tkn.tu-berlin.de
remote=(ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host")
test_root=$("${remote[@]}" "set -eu
  test_root=\$(mktemp -d '$irs_run/logs/munich-periodic.XXXXXX')
  mkdir \"\$test_root/ns-3.40\"
  rsync -a --exclude=/build --exclude=/cmake-cache --exclude=/results \
    --exclude=/.git --exclude='/.lock-ns3*' --exclude=/contrib/sionna \
    '$irs_run/ns-3.40/' \"\$test_root/ns-3.40/\"
  mkdir -p \"\$test_root/ns-3.40/contrib/sionna\"
  rsync -a --exclude=/.git '$irs_run/ns-3.40/contrib/sionna/' \"\$test_root/ns-3.40/contrib/sionna/\"
  printf '%s\\n' \"\$test_root\"" < /dev/null)
printf 'Periodic CSI test directory: %s\n' "$test_root"
COPYFILE_DISABLE=1 tar -cf - \
  model/sionna-propagation-cache.{cc,h} test/sionna-test-suite.cc \
  examples/{CMakeLists.txt,example-munich-crowd.cc,example-munich-crowd.sh,munich-crowd-layout.txt,plot-munich-crowd-doppler.py} | \
  "${remote[@]}" "tar -xf - -C '$test_root/ns-3.40/contrib/sionna'"
"${remote[@]}" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run' '$test_root'" <<'AI1_PERIODIC_CSI'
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
  "--serverUrl=$endpoint" --simTime=0.6 --periodicCsi=true --udpTraffic=false \
  2>&1 | tee "$test_root/launcher.log"
result=$(sed -n 's/^Munich crowd results: //p' "$test_root/launcher.log")
python - "$result" <<'PY'
from csv import DictReader
from pathlib import Path
import re
import sys

result = Path(sys.argv[1])
traffic_log = (result / "traffic.log").read_text().splitlines()
begin = next(i for i, line in enumerate(traffic_log) if line.startswith("station,udp_tx_packets,"))
stations = list(DictReader(traffic_log[begin:begin + 6]))
assert len(stations) == 5
assert all(int(row["udp_tx_packets"]) == int(row["udp_rx_packets"]) == 0 for row in stations)
for station in range(1, 6):
    with (result / f"sta-{station}-periodic-csi.csv").open() as stream:
        assert [int(row["sample_time_ns"]) for row in DictReader(stream)] == list(range(0, 600_000_000, 1_000_000))
windows = re.findall(r"STA \d: (\d+)/(\d+) usable Doppler windows", (result / "doppler.log").read_text())
assert len(windows) == 5 and all(int(valid) == int(total) > 0 for valid, total in windows)
assert (result / "micro-doppler-map.png").stat().st_size > 0
print(f"Validated 600 aligned CSI epochs on five STAs with zero UDP packets: {result}")
PY
AI1_PERIODIC_CSI
```
