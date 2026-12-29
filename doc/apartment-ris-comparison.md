# Apartment TCP comparison with and without RIS

The external `apartment/apartment.xml` scene is supplied by the local TGax
model library. Both runs use SISO HE at 20 MHz, −8 dBm TX power, TCP
Cubic, identical RNG streams, and static AP/STA positions
`(-1, 0.5, 1.5)` and `(-3.75, 2.75, 1.5)` m. The 20 × 20 reflective
panel is mounted beside the doorway at `(-2.6, 3.452, 1.6)` m with
azimuth −90°, 25 mm pitch and
80% reflection efficiency. Each run simulates 10 s. Mean application
goodput is the delivered TCP payload divided by the 9 s traffic interval.

## Build and measure on ai1

The commands reuse the validated Scratch build and install no packages.
The last run used Python 3.12.16, Sionna RT 2.2.0, Mitsuba 3.9.1 and
Dr.Jit 1.5.0. The job reports the actual versions and selects LLVM for
the two static channel calculations.

```bash
set -euo pipefail
project=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F/logs/munich-broadcast.4SVE6N
remote=(ssh -J lab00.tkn.tu-berlin.de -o BatchMode=yes -o ConnectTimeout=8 zubow@ai1.tkn.tu-berlin.de)
COPYFILE_DISABLE=1 tar -cf - examples/example-sumimo-sionna.cc | \
  "${remote[@]}" "tar -xf - -C '$project/ns-3.40/contrib/sionna'"
COPYFILE_DISABLE=1 tar -cf - -C /Users/zubow/Projects/tgax-sim/ext_models apartment | \
  "${remote[@]}" "tar -xf - -C '$project/ns-3.40/contrib/sionna/model/ns3sionna/models'"
"${remote[@]}" "TMPDIR='$project' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$project'" <<'AI1'
set -euo pipefail
project=$1
cd "$project/ns-3.40"
server="$PWD/contrib/sionna/model/ns3sionna"
logs=$(mktemp -d "$project/apartment-ris.XXXXXX")
mkdir -p "$logs/cache" "$logs/off" "$logs/on"
export CUDA_VISIBLE_DEVICES='' PYTHONDONTWRITEBYTECODE=1
export XDG_CACHE_HOME="$logs/cache" DRJIT_CACHE_DIR="$logs/cache/drjit" MPLCONFIGDIR="$logs/cache/matplotlib"
printf 'Comparison logs: %s\n' "$logs"
python --version 2>&1 | tee "$logs/versions.log"
python "$server/tests/test_imports.py" 2>&1 | tee -a "$logs/versions.log"
cmake --build cmake-cache --parallel 4 --target ns3sionna-example-sumimo-sionna 2>&1 | tee "$logs/build.log"
python -u "$server/ns3sionna_router.py" --bind 'tcp://127.0.0.1:*' \
  --rt-mode 1 --rt-samples-per-src 16384 --worker-timeout 60 > "$logs/router.log" 2>&1 &
router_pid=$!
trap 'kill "$router_pid" 2>/dev/null || true; wait "$router_pid" 2>/dev/null || true' EXIT
for ((attempt=0; attempt<60; attempt++)); do
  if grep -q '^Sionna ROUTER ready at ' "$logs/router.log"; then break; fi
  kill -0 "$router_pid"
  sleep 1
done
endpoint=$(sed -n 's/^Sionna ROUTER ready at //p' "$logs/router.log")
test -n "$endpoint"
for state in off on; do
  timeout 300 ./ns3 run --no-build --cwd "$logs/$state" ns3sionna-example-sumimo-sionna -- \
    "--serverUrl=$endpoint" "--apartmentRis=$state" --antennas=1 --simTime=10 --snr=true \
    2>&1 | tee "$logs/$state/run.log"
  grep 'Mbit/s mean TCP goodput' "$logs/$state/run.log"
done
AI1
```

## Measured result

| Setup | Mean TCP goodput |
| --- | ---: |
| Without RIS | 46.9679 Mbit/s |
| With focused RIS | 86.551 Mbit/s |

A geometric visibility check found both legs clear for all 400 panel cells.
These are single-run results for the fixed positions and settings above.
The southeast cutaways use the same camera and show one dominant ordinary
path in cyan and the additional RIS path in orange. Walls are shortened
for the illustrations. The simulation uses the full-height geometry.

Logs and per-interval CSVs are under
`/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F/logs/munich-broadcast.4SVE6N/apartment-ris.a0KLvB/`
on ai1.
