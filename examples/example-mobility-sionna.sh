#!/bin/bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.."

echo "Running ns3"
./ns3 run --no-build ns3sionna-example-mobility-sionna

echo "Plotting results"
python3 ./contrib/sionna/examples/plot_snr.py example-mobility-sionna-snr.csv