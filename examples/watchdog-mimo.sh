#!/usr/bin/env bash
# watchdog-mimo.sh - sweeps the MU-MIMO monolith (performance-sionna-mumimo-monolith)
# over every combination of the lists in the SWEEP block. It owns the Sionna
# server, restarts it after a crash, retries the run, skips finished runs when
# started again on the same results root, and writes runs.csv (one row per run)
# plus metadata.txt in every run directory. After SWEEP_TIMEOUT_SECONDS, and
# whenever the watchdog ends, a guard kills every process the sweep started.
#
# Usage: bash watchdog-mimo.sh [--dry-run] [--output-dir DIR] [--name=value ...]
#   --help            print this header and every setting below with its value
#   --help-monolith   print every C++ flag of the monolith (needs a built binary)
#   --dry-run         print the planned runs and runner commands; run nothing
#   --output-dir DIR  results root; reuse a root to resume (finished runs skipped)
#   --name=value      extra monolith flag for every run, e.g. --simulationTimeSeconds=5
#
# Run name: <scenario>-p<placement>_<rate>_<power>dBm_<speed>mps_ct<ms>ms_
#           <APs>AP<antennas>_<STAs>STA<antennas>_s<seed>
# e.g. apartment-p2_ideal_20dBm_0mps_ct0ms_1AP4_1STA1_s1. p<k> is the k-th entry
# of PLACEMENTS; its coordinates and label are in runs.csv and metadata.txt.
# Plot a finished sweep: python3 contrib/sionna/tools/plot_results.py <results root>
set -euo pipefail
EXAMPLES_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
NS3_DIR=$(cd -- "$EXAMPLES_DIR/../../.." && pwd)
SERVER_DIR="$EXAMPLES_DIR/../model/ns3sionna"
RUNNER="$EXAMPLES_DIR/performance-sionna-mumimo-monolith.sh"

# ═══ SWEEP - one simulation per combination of these lists ═════════════════════
# Placements: "scenario|AP x,y,z|STAs|label". STAs is "x,y,z;x,y,z;..." (one entry
# per station), "arc:radius,startDeg,endDeg[,z]" (stations side by side on an arc
# around the AP, spread evenly for every station count) or empty (scene default;
# apartment: random STAs in the AP room). scenario loads
# models/<scenario>/<scenario>.xml; label only goes to the metadata.
# Apartment STAs must lie in the wall-free areas used by performance-sionna-tcp.cc:
# zone 0 AP room x -2.9..-0.7, y 0.5..3.0 | zone 1 room with door x -5..-4, y 3.0 |
# zone 2 room without door x -4.5, y 0.6..2.0 (z 1.6 in all three).
# Comments: mean SNR at 20 dBm in 2-s test runs, ideal rates, 1 -> 4 -> 8 AP antennas
# (MRT). Below -82 dBm received power ns-3 drops the preamble, so beacons,
# association and data fail; beamforming cannot help there.
PLACEMENTS=(
    "apartment|-1,0.5,1.5|-2,1.5,1.6|los"      # zone 0, AP room, 1.4 m: 47 -> 59 dB
    "apartment|-1,0.5,1.5|-4.5,3,1.6|nlos"     # zone 1, room with door, 4.3 m: 38 -> 45 -> 50 dB
    "apartment|-1,0.5,1.5|-4.5,1.3,1.6|nlos"   # zone 2, room without door, 3.6 m: 47 -> 49 dB
    # "apartment|-1,0.5,1.5|arc:1.5,95,175,1.6|arc"  # station sweep: STAs side by side, AP room
    # Munich (run it on its own with TX_POWERS=(20)); AP on a roof, STA in the street, LoS:
    # "munich|8.5,21,27|30,60,1.5|los"         # 51 m: 18 -> 24 dB (1 -> 8), 31 -> 75 Mb/s
    # LoS spots measured at 20 dBm: (25,30,1.5) 32 m 21 -> 33 dB; (20,45,1.5) 37 m
    # 25 -> 31 dB; (60,21,1.5) 57 m and (45,90,1.5) 82 m: no link (30 dBm: 14 -> 23 dB).
)
if [[ -n ${SWEEP_PLACEMENT:-} ]]; then
    PLACEMENTS=("$SWEEP_PLACEMENT")
fi
CHECK_APARTMENT_AREAS=true      # false: allow apartment STAs outside the areas above
read -r -a RATE_CONTROLS <<< "${SWEEP_RATE_CONTROLS:-ideal minstrel}"  # ideal: SionnaIdealRateWifiManager | minstrel: Minstrel-HT
read -r -a TX_POWERS <<< "${SWEEP_TX_POWERS:-20 30}"               # total transmit power per device, dBm
SPEEDS=(0)                      # STA random-walk speed, m/s; 0 = static
COHERENCE_TIMES=(0)             # Sionna cache coherence time, ms; 0 = dynamic
read -r -a AP_ANTENNAS <<< "${SWEEP_AP_ANTENNAS:-1 2 3 4 5 6 7 8}"   # 1 = SISO; 1 STA: MRT; 2+ STAs: MU ZF/RZF
read -r -a NUM_STAS <<< "${SWEEP_NUM_STAS:-1}"                    # 1..8; MU needs AP antennas >= STAs x STA antennas
STA_ANTENNAS=(1)                # antennas per STA (1xN row); 1 STA: 1..8 (SVD), MU: 1..4, one stream each
SEEDS=(1)                       # shared ns-3/Sionna seed
# Station sweep (replaces performance-sionna-mumimo-sta-sweep.sh): the arc
# placement with AP_ANTENNAS=(8) NUM_STAS=(1 2 3 4 5 6 7 8); ARRAY_ROWS=2 gives
# its former 2x4 array.

# ═══ FIXED SETTINGS - identical for every run ══════════════════════════════════
export TRANSPORT=udp            # udp: saturated downlink, no transport ACKs | tcp
export DATA_RATE=1000           # offered load per STA, Mb/s (above capacity = saturated)
export SIMULATION_TIME_SECONDS=${SIMULATION_TIME_SECONDS:-10}
export TRAFFIC_START_SECONDS=1  # traffic starts after association
export REPORT_INTERVAL_MS=100   # throughput reporting interval
export CHANNEL_WIDTH_MHZ=20     # 20 | 40 | 80 | 160
export CHANNEL=0                # 0 = default 5 GHz channel for the width
export LDPC=true                # LDPC coding; needed for MCS 10/11 and MU above 20 MHz
export MU_GROUPING=fixed        # 2+ STAs: fixed = always try the full group | adaptive
export PRECODING=zf             # 2+ STAs: zf | rzf (then set RZF_ALPHA)
export RZF_ALPHA=
export REVERSE_PATH=reciprocal-he  # STA uplink: reciprocal-he | legacy24
export ARRAY_ROWS=1             # AP array rows; must divide the antenna count
export ANTENNA_SPACING_LAMBDA=0.5
export NOISE_FIGURE_DB=7
export MODE=2                   # Sionna mode: 1=P2P, 2=P2MP, 3=lookahead
export NUM_RES=16               # Sionna sub-mode/depth
export CACHING=true             # reuse ray-traced channels while coherent
export RNG_RUN=1
# Recordings, written next to throughput_results.csv in every run.
export ENABLE_SNR=true          # snr_results.csv: SNR per received data frame (SNR plots)
export ENABLE_MIMO_TRACE=false  # mimo_rx_results.csv / mu_rx_results.csv per PPDU
export ENABLE_MU_DIAGNOSTICS=false
export ENABLE_POSITIONS=false
export ENABLE_RATE_TRACE=false
export ENABLE_PCAP=false
export ENABLE_THROUGHPUT_10MS=false
export VERBOSE=false

# ═══ SERVER AND SUPERVISION ════════════════════════════════════════════════════
START_SERVER=true               # false: use a server already listening on SERVER_URL
export SERVER_URL=tcp://localhost:5555
SERVER_PYTHON=${SERVER_PYTHON:-python3}  # Python of the Sionna environment
RT_FAST=${RT_FAST:-false}                   # false: depth 5, diffuse, diffraction | true: depth 3
EQUIDISTANT_WALK_STEPS=100000   # server mobility tick, ns
SERVER_STARTUP_TIMEOUT_SECONDS=120
RUN_TIMEOUT_SECONDS=1800        # per run; 0 = no limit
SWEEP_TIMEOUT_SECONDS=${SWEEP_TIMEOUT_SECONDS:-7200}  # whole sweep incl. build; then every process it started is killed; 0 = no limit
MAX_RETRIES=3                   # retries per run after a server crash or timeout
CHECK_INTERVAL=1                # seconds between server-liveness checks
BUILD=${BUILD:-true}             # build the monolith once before the sweep
OUTPUT_BASE=${OUTPUT_BASE:-"$NS3_DIR/results/mumimo-monolith/$(date +%Y%m%d_%H%M%S)-watchdog"}
# ═══ END OF SETTINGS ═══════════════════════════════════════════════════════════

say() { printf '[watchdog] %s\n' "$*"; }
die() { printf '[watchdog] error: %s\n' "$*" >&2; exit 2; }
arc_positions() {  # AP "x,y,z", "radius,startDeg,endDeg[,z]", count -> "x,y,z;..."
    LC_ALL=C awk -v ap="$1" -v arc="$2" -v n="$3" 'BEGIN {
        split(ap, a, ","); split(arc, r, ","); z = (r[4] == "" ? 1.6 : r[4])
        for (i = 0; i < n; i++) {
            t = (r[2] + (r[3] - r[2]) * (i + 0.5) / n) * atan2(0, -1) / 180
            printf "%s%.3f,%.3f,%s", (i ? ";" : ""), a[1] + r[1] * cos(t), a[2] + r[1] * sin(t), z
        }
    }'
}
in_apartment_area() {  # "x,y,z" inside one of the three verified apartment zones?
    LC_ALL=C awk -v p="$1" 'BEGIN { split(p, c, ","); x = c[1]; y = c[2]; e = 1e-3
        exit !((x >= -2.9-e && x <= -0.7+e && y >= 0.5-e && y <= 3.0+e) ||
               (x >= -5.0-e && x <= -4.0+e && y >= 3.0-e && y <= 3.0+e) ||
               (x >= -4.5-e && x <= -4.5+e && y >= 0.6-e && y <= 2.0+e)) }'
}

case ${1:-} in
    --help|-h)
        sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'
        sed -n '/^# ═══ SWEEP/,/^# ═══ END/p' "$0"
        exit 0 ;;
    --help-monolith)
        exec bash "$RUNNER" --PrintHelp ;;
esac
DRY_RUN=false
EXTRA=()
while (($#)); do
    case $1 in
        --dry-run) DRY_RUN=true; shift ;;
        --output-dir) (($# > 1)) || die "--output-dir needs a directory"; OUTPUT_BASE=$2; shift 2 ;;
        --output-dir=*) OUTPUT_BASE=${1#*=}; shift ;;
        --outputDirectory=*) die "use --output-dir; each run's directory is set by the watchdog" ;;
        --sim_min_stas=*|--sim_max_stas=*|--antennaCount=*|--staAntennaCount=*|--streams=*|--txPower=*|--seed=*|--environment=*)
            die "$1 is a sweep dimension; edit its list in the SWEEP block" ;;
        --*=*) EXTRA+=("$1"); shift ;;
        *) die "unknown argument '$1' (see --help)" ;;
    esac
done
[[ -n $OUTPUT_BASE ]] || die "output directory cannot be empty"
[[ $OUTPUT_BASE == /* ]] || OUTPUT_BASE="$PWD/$OUTPUT_BASE"

# ── Plan every run first, so bad settings fail before anything starts ─────────
RUNS=()  # name|scene|placement|label|ap|sta|rate|power|speed|ct|antennas|stas|sa|seed
p=0
for placement in "${PLACEMENTS[@]}"; do
    p=$((p + 1))
    IFS='|' read -r scene ap sta label extra <<< "$placement"
    [[ -n $scene && -z ${extra:-} ]] ||
        die "PLACEMENTS entry $p must be 'scenario|AP x,y,z|STA x,y,z;...|label': $placement"
    [[ -f $SERVER_DIR/models/$scene/$scene.xml ]] ||
        die "PLACEMENTS entry $p: no scene models/$scene/$scene.xml"
    for rate in "${RATE_CONTROLS[@]}"; do
    [[ $rate == ideal || $rate == minstrel ]] || die "RATE_CONTROLS accepts ideal or minstrel, got '$rate'"
    for power in "${TX_POWERS[@]}"; do
    for speed in "${SPEEDS[@]}"; do
    for ct in "${COHERENCE_TIMES[@]}"; do
    for antennas in "${AP_ANTENNAS[@]}"; do
    [[ $antennas =~ ^[1-8]$ ]] || die "AP_ANTENNAS accepts 1..8, got '$antennas'"
    for stas in "${NUM_STAS[@]}"; do
    [[ $stas =~ ^[1-8]$ ]] || die "NUM_STAS accepts 1..8, got '$stas'"
    for sa in "${STA_ANTENNAS[@]}"; do
    [[ $sa =~ ^[1-8]$ ]] || die "STA_ANTENNAS accepts 1..8, got '$sa'"
    if ((stas > 1 && (stas * sa > antennas || sa > 4))) || ((sa > 1 && antennas < 2)); then
        say "skip $stas STAs x $sa antennas with $antennas AP antennas: MU needs one AP antenna per STA antenna (at most 4 per STA), a multi-antenna STA two AP antennas"
        continue
    fi
    sta_now=$sta
    if [[ $sta == arc:* ]]; then
        [[ ${sta#arc:} =~ ^[0-9.]+,-?[0-9.]+,-?[0-9.]+(,[0-9.]+)?$ && -n $ap ]] ||
            die "PLACEMENTS entry $p: use arc:radius,startDeg,endDeg[,z] with an AP position as centre"
        sta_now=$(arc_positions "$ap" "${sta#arc:}" "$stas")
    fi
    if [[ -n $sta_now ]]; then
        IFS=';' read -r -a sta_list <<< "$sta_now"
        ((${#sta_list[@]} == stas)) ||
            die "PLACEMENTS entry $p has ${#sta_list[@]} STA position(s) but NUM_STAS has $stas; give one per STA, use arc: or leave STA positions empty"
        if [[ $scene == apartment && $CHECK_APARTMENT_AREAS == true ]]; then
            for position in "${sta_list[@]}"; do
                in_apartment_area "$position" ||
                    die "PLACEMENTS entry $p: STA $position is outside the wall-free apartment zones listed above PLACEMENTS; move it or set CHECK_APARTMENT_AREAS=false"
            done
        fi
    fi
    for seed in "${SEEDS[@]}"; do
        name="${scene}-p${p}_${rate}_${power}dBm_${speed}mps_ct${ct}ms_1AP${antennas}_${stas}STA${sa}_s${seed}"
        RUNS+=("$name|$scene|$p|$label|$ap|$sta_now|$rate|$power|$speed|$ct|$antennas|$stas|$sa|$seed")
    done; done; done; done; done; done; done; done
done
((${#RUNS[@]})) || die "no runs planned; check the SWEEP lists"

done_marker() { echo "$OUTPUT_BASE/$1/run/stas-$2/summary.csv"; }
runner_env() {  # environment of one run, from its RUNS entry
    local mobile=true
    [[ $speed =~ ^0*(\.0*)?$ ]] && mobile=false
    echo BUILD=false RUN_TIMEOUT_SECONDS=0 START_SERVER=false RUN_LABEL="$name" \
         ENVIRONMENT="$scene/$scene.xml" AP_POSITION="$ap" STA_POSITIONS="$sta" \
         RATE_CONTROL="$rate" TX_POWER="$power" MOBILE_SCENARIO="$mobile" MOBILE_SPEED="$speed" \
         COHERENCE_TIME="$ct" SEED="$seed" OUTPUT_DIR="$OUTPUT_BASE/$name"
}
runner_args() {
    echo --sim_min_stas="$stas" --sim_max_stas="$stas" --antennaCount="$antennas" \
         --staAntennaCount="$sa" --streams="$sa"
}

if [[ $DRY_RUN == true ]]; then
    for run in "${RUNS[@]}"; do
        IFS='|' read -r name scene p label ap sta rate power speed ct antennas stas sa seed <<< "$run"
        printf '%s (%s)\n  ' "$name" "${label:-no label}"
        # shellcheck disable=SC2046
        env $(runner_env) bash "$RUNNER" --dry-run $(runner_args) "${EXTRA[@]}" | tail -n 1
    done
    say "${#RUNS[@]} runs planned; results root: $OUTPUT_BASE"
    exit 0
fi

# ── Server and process supervision ────────────────────────────────────────────
server_pid=''
run_pid=''
server_starts=0
stop_run() {  # the runner traps TERM and stops its own ns-3 process group
    if [[ -n $run_pid ]]; then
        kill -TERM -- "-$run_pid" 2>/dev/null || true
        for _ in {1..50}; do kill -0 "$run_pid" 2>/dev/null || break; sleep 0.1; done
        kill -KILL -- "-$run_pid" 2>/dev/null || true
        wait "$run_pid" 2>/dev/null || true
        run_pid=''
    fi
}
stop_server() {
    if [[ -n $server_pid ]]; then
        kill -TERM "$server_pid" 2>/dev/null || true
        kill -KILL "$server_pid" 2>/dev/null || true
        wait "$server_pid" 2>/dev/null || true
        server_pid=''
    fi
}
trap 'stop_run; stop_server' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
start_server() {
    "$SERVER_PYTHON" - <<'PORT_CHECK' || return 2
import socket
with socket.socket() as probe:
    probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        probe.bind(('127.0.0.1', 5555))
    except OSError as error:
        raise SystemExit('Port 5555 is in use: stop that server or set START_SERVER=false (' + str(error) + ')')
PORT_CHECK
    server_starts=$((server_starts + 1))
    local log="$OUTPUT_BASE/logs/server-$server_starts.log"
    local args=(--model_folder="$SERVER_DIR/models" --equidistant_walk_steps="$EQUIDISTANT_WALK_STEPS")
    [[ $RT_FAST == true ]] && args+=(--rt_fast)
    say "starting Sionna server; log: $log"
    (cd -- "$SERVER_DIR"; exec "$SERVER_PYTHON" -u ns3sionna_server.py "${args[@]}") > "$log" 2>&1 &
    server_pid=$!
    local deadline=$((SECONDS + SERVER_STARTUP_TIMEOUT_SECONDS))
    while ((SECONDS < deadline)); do
        if ! kill -0 "$server_pid" 2>/dev/null; then
            tail -n 20 -- "$log" >&2
            say "server exited during startup; see $log (wrong SERVER_PYTHON environment?)" >&2
            return 2
        fi
        grep -q 'Sionna server socket ready' "$log" && return 0
        sleep 0.25
    done
    say "server not ready after ${SERVER_STARTUP_TIMEOUT_SECONDS}s; see $log" >&2
    return 2
}
server_alive() { [[ $START_SERVER != true ]] || kill -0 "$server_pid" 2>/dev/null; }

command -v setsid >/dev/null || die "setsid is required"
[[ $START_SERVER != true || $SERVER_URL == tcp://localhost:5555 ]] ||
    die "START_SERVER=true only supports tcp://localhost:5555"
[[ $SWEEP_TIMEOUT_SECONDS =~ ^[0-9]+$ ]] || die "SWEEP_TIMEOUT_SECONDS must be a whole number of seconds"
mkdir -p -- "$OUTPUT_BASE/logs"

# ── Sweep time limit ──────────────────────────────────────────────────────────
# Runs and ns-3 get their own sessions (setsid), so a process-group kill misses
# them. Instead every process started below (build, server, runner, ns-3 and their
# children) inherits WATCHDOG_MIMO_TAG in its environment. The guard ends the
# watchdog after SWEEP_TIMEOUT_SECONDS, then kills whatever still carries the tag;
# it does the same when the watchdog finishes, fails or is killed.
sweep_tag="$$-$(date +%s%N)"
kill_tagged() {  # KILL every process whose environment carries sweep_tag; count in $tagged
    local environ entry entries
    tagged=0
    for environ in /proc/[0-9]*/environ; do
        mapfile -d '' -t entries 2>/dev/null < "$environ" || continue
        for entry in "${entries[@]}"; do
            [[ $entry == "WATCHDOG_MIMO_TAG=$sweep_tag" ]] || continue
            environ=${environ#/proc/}
            kill -KILL "${environ%/environ}" 2>/dev/null && tagged=$((tagged + 1))
            break
        done
    done
}
guard() {  # runs in a subshell; $$ is still the watchdog
    trap - EXIT
    trap '' INT TERM HUP  # outlive a kill of the watchdog so the cleanup below runs
    local deadline=$((SECONDS + SWEEP_TIMEOUT_SECONDS)) total=0
    while kill -0 "$$" 2>/dev/null; do
        if ((SWEEP_TIMEOUT_SECONDS > 0 && SECONDS >= deadline)); then
            say "sweep time limit of ${SWEEP_TIMEOUT_SECONDS}s reached; stopping the run, the server and everything they started" >&2
            say "resume: start the same command with --output-dir $OUTPUT_BASE" >&2
            kill -TERM "$$" 2>/dev/null || true  # normal cleanup first: stop_run, stop_server
            for _ in {1..30}; do kill -0 "$$" 2>/dev/null || break; sleep 1; done
            kill -KILL "$$" 2>/dev/null || true
            break
        fi
        sleep 5
    done
    for _ in 1 2 3; do  # repeat: a dying runner may have started one more child
        kill_tagged
        ((tagged)) || break
        total=$((total + tagged))
        sleep 1
    done
    ((total == 0)) || say "killed $total leftover process(es) of this sweep" >&2
}
guard &  # started before the export, so the guard itself carries no tag
export WATCHDOG_MIMO_TAG=$sweep_tag
if [[ $BUILD == true ]]; then
    (cd -- "$NS3_DIR" && ./ns3 build ns3sionna-performance-sionna-mumimo-monolith -j 2) ||
        die "build failed"
fi
if [[ $START_SERVER == true ]]; then start_server || exit 2; fi
CSV="$OUTPUT_BASE/runs.csv"
FIELDS=name,scenario,placement,label,ap_position,sta_positions,rate_control,tx_power_dbm,speed_mps,coherence_ms,aps,ap_antennas,stas,sta_antennas,seed,transport,data_rate_mbps,channel_width_mhz,simulation_time_s,extra_flags
[[ -f $CSV ]] || echo "$FIELDS" > "$CSV"

total=${#RUNS[@]}
index=0
for run in "${RUNS[@]}"; do
    index=$((index + 1))
    IFS='|' read -r name scene p label ap sta rate power speed ct antennas stas sa seed <<< "$run"
    run_dir="$OUTPUT_BASE/$name"
    if [[ -f $(done_marker "$name" "$stas") ]]; then
        say "[$index/$total] done already: $name"
        continue
    fi
    if [[ -e $run_dir ]]; then  # interrupted earlier; keep it for inspection
        mkdir -p -- "$OUTPUT_BASE/failed"
        mv -- "$run_dir" "$OUTPUT_BASE/failed/$name.interrupted-$(date +%s)"
    fi
    attempt=0
    while true; do
        attempt=$((attempt + 1))
        log="$OUTPUT_BASE/logs/$name.attempt-$attempt.log"
        if ! server_alive; then stop_server; start_server || exit 2; fi
        say "[$index/$total] $name (${label:-no label}), attempt $attempt"
        # shellcheck disable=SC2046
        command=(env $(runner_env) bash "$RUNNER" $(runner_args) "${EXTRA[@]}")
        [[ $RUN_TIMEOUT_SECONDS =~ ^0+$ ]] ||
            command=(timeout --signal=TERM --kill-after=5 "$RUN_TIMEOUT_SECONDS" "${command[@]}")
        setsid "${command[@]}" > "$log" 2>&1 &
        run_pid=$!
        status=0
        while kill -0 "$run_pid" 2>/dev/null; do
            if ! server_alive; then stop_run; status=125; break; fi
            sleep "$CHECK_INTERVAL"
        done
        if [[ -n $run_pid ]]; then
            wait "$run_pid" || status=$?
            if ((status != 0)); then stop_run; else run_pid=''; fi
        fi
        if ((status == 0)); then
            printf '%s\n' "name=$name" "scenario=$scene" "placement=p$p" "label=$label" \
                "ap_position=$ap" "sta_positions=$sta" "rate_control=$rate" "tx_power_dbm=$power" \
                "speed_mps=$speed" "coherence_ms=$ct" "aps=1" "ap_antennas=$antennas" \
                "stas=$stas" "sta_antennas=$sa" "seed=$seed" "transport=$TRANSPORT" \
                "data_rate_mbps=$DATA_RATE" "channel_width_mhz=$CHANNEL_WIDTH_MHZ" \
                "simulation_time_s=$SIMULATION_TIME_SECONDS" "extra_flags=${EXTRA[*]}" \
                > "$run_dir/metadata.txt"
            printf '%s,%s,p%s,%s,"%s","%s",%s,%s,%s,%s,1,%s,%s,%s,%s,%s,%s,%s,%s,"%s"\n' \
                "$name" "$scene" "$p" "$label" "$ap" "$sta" "$rate" "$power" "$speed" "$ct" \
                "$antennas" "$stas" "$sa" "$seed" "$TRANSPORT" "$DATA_RATE" "$CHANNEL_WIDTH_MHZ" \
                "$SIMULATION_TIME_SECONDS" "${EXTRA[*]}" >> "$CSV"
            break
        fi
        mkdir -p -- "$OUTPUT_BASE/failed"
        [[ -e $run_dir ]] && mv -- "$run_dir" "$OUTPUT_BASE/failed/$name.attempt-$attempt"
        server_alive || status=125
        if (( (status == 125 || status == 124 || status == 137) && attempt <= MAX_RETRIES )); then
            say "server crash or timeout (exit $status); retry $attempt/$MAX_RETRIES" >&2
            [[ $START_SERVER == true ]] && stop_server
            continue
        fi
        tail -n 30 -- "$log" >&2
        die "$name failed (exit $status); log: $log. Fix it and start the same command with --output-dir $OUTPUT_BASE to resume"
    done
done
say "all $total runs finished; results: $OUTPUT_BASE"
say "plot: python3 $EXAMPLES_DIR/../tools/plot_results.py $OUTPUT_BASE"
