#!/usr/bin/env bash
# Run the Munich UDP example, then create the per-STA micro-Doppler map.
set -euo pipefail

example_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd -- "$example_dir/../../.."
mkdir -p results
output=$(mktemp -d "results/munich-crowd.XXXXXX")
printf 'Munich crowd results: %s/%s\n' "$PWD" "$output"
./ns3 run --no-build ns3sionna-example-munich-crowd -- "$@" --outputDir="$output" \
    | tee "$output/traffic.log"
MPLBACKEND=Agg "${PYTHON:-python3}" "$example_dir/plot-munich-crowd-doppler.py" "$output" \
    | tee "$output/doppler.log"
