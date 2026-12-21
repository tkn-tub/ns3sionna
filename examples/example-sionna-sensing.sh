#!/bin/bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.."

echo "Running ns3"
./ns3 run --no-build ns3sionna-example-sionna-sensing -- "--environment=${ENVIRONMENT:-simple_room/simple_room.xml}" "$@"

echo "Plotting results"
shopt -s nullglob
csi_files=(csi_node*.csv)
if ((${#csi_files[@]} == 0)); then
    echo "No CSI files were generated" >&2
    exit 1
fi
python3 ./contrib/sionna/examples/plot_csi.py "${csi_files[@]}"
