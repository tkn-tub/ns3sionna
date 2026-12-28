#!/usr/bin/env bash
# Compare a fixed SISO link with no IRS and two static phase profiles.
# Usage: bash example-ris-simple.sh [server-url]
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/../../.."
server_url=${1:-tcp://127.0.0.1:5556}
mkdir -p results
output=$(mktemp -d "results/ris-simple.XXXXXX")
printf 'RIS results: %s/%s\n' "$PWD" "$output"

for profile in baseline uniform shifted; do
    case "$profile" in
        baseline) options=(--irs=0) ;;
        uniform) options=(--irs=1 --secondPhase=0) ;;
        shifted) options=(--irs=1 --secondPhase=3.141592653589793) ;;
    esac
    ./ns3 run --no-build ns3sionna-example-passive-irs -- \
        "--serverUrl=$server_url" "--cfrCsv=$output/$profile.csv" "${options[@]}" \
        | tee "$output/$profile.log"
done
