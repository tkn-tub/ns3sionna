#!/bin/bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.."

echo "Running ns3"
./ns3 run --no-build ns3sionna-example-sionna-sensing

echo "Plotting results"
python3 ./contrib/sionna/examples/plot_csi.py csi_node0.csv csi_node1.csv
