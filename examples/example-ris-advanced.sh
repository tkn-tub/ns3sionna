#!/usr/bin/env bash
# Compare IRS path selections on a moving 2x2 link across a profile switch.
# Usage: bash example-ris-advanced.sh [server-url]
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/../../.."
server_url=${1:-tcp://127.0.0.1:5556}
mkdir -p results
output=$(mktemp -d "results/ris-advanced.XXXXXX")
printf 'RIS results: %s/%s\n' "$PWD" "$output"

for paths in double all; do
    # Both selections use the same scene and trajectory. "all" adds the
    # direct IRS path and one-sided wall paths to the two-sided paths.
    ./ns3 run --no-build ns3sionna-example-passive-irs -- \
        "--serverUrl=$server_url" "--cfrCsv=$output/$paths.csv" \
        "--irsWallPaths=$paths" --mimo=1 --movingRx=1 --switchProfile=1 --secondPhase=0.7 \
        | tee "$output/$paths.log"
done
