#!/bin/bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.."

echo "Running ns3"
./ns3 run --no-build ns3sionna-example-sionna-sensing-mobile

echo "Plotting results"
python3 ./contrib/sionna/examples/plot3d_mobile_csi.py example-sionna-sensing-mobile.csv example-sionna-sensing-mobile-pathloss.csv example-sionna-sensing-mobile-time-pos.csv
