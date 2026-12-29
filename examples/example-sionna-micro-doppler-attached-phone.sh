#!/usr/bin/env bash
# Record CSI from a phone attached to a walking mesh and plot micro-Doppler.
# Start the Sionna server with NS3SIONNA_PASSIVE_GT_CSV=$RUN_DIR/passive_ground_truth.csv.
set -euo pipefail

example_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ns3_root="$(cd -- "$example_dir/../../.." && pwd)"
target=ns3sionna-example-sionna-micro-doppler-attached-phone
RUN_DIR="${RUN_DIR:-$ns3_root/results/attached-phone}"
mkdir -p "$RUN_DIR"

if [[ "${SKIP_NS3:-0}" != 1 ]]; then
    if [[ -z "${NS3_BIN:-}" ]]; then
        shopt -s nullglob
        binaries=("$ns3_root"/build/contrib/sionna/examples/ns3*-"$target"-*)
        if (( ${#binaries[@]} != 1 )); then
            printf 'Build %s and set NS3_BIN to its executable if needed.\n' "$target" >&2
            exit 1
        fi
        NS3_BIN=${binaries[0]}
    fi
    NS3_BIN="$(cd -- "$(dirname -- "$NS3_BIN")" && pwd)/$(basename -- "$NS3_BIN")"
    waypoints='2.2,3.9,0.86;2.2,2.7,0.86;2.8,3.9,0.86;2.8,2.7,0.86;2.2,3.9,0.86'
    (
        cd -- "$RUN_DIR"
        "$NS3_BIN" --serverAddress="${SERVER_ADDRESS:-tcp://127.0.0.1:5555}" \
            --echoIntervalMs="${ECHO_INTERVAL_MS:-5}" --caching="${CACHING:-false}" \
            --fixedCoherenceTimeMs="${COHERENCE_MS:-10}" \
            --simEndTimeSec="${SIM_END_SEC:-6}" --verbose=false --tracing=false \
            --passiveAnimManifest=meshes/human_walk/human_walk_animation.json \
            --passiveSpeed="${PASSIVE_SPEED:-1.0}" --passiveWaypoints="${PASSIVE_WAYPOINTS:-$waypoints}" \
            --attachOffsetX="${ATTACH_OFFSET_X:-0.3}" --attachOffsetY="${ATTACH_OFFSET_Y:-0.0}" \
            --attachOffsetZ="${ATTACH_OFFSET_Z:-0.0}" --attachFollowHeading="${ATTACH_FOLLOW_HEADING:-true}"
    )
fi

exec "${PYTHON:-python3}" "$example_dir/example-sionna-micro-doppler-attached-phone.py" "$RUN_DIR" "$@"
