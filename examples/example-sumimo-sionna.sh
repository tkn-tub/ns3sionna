#!/bin/bash
# Minimal SU-MIMO example: one AP sends TCP to one station, both with N antennas,
# in a simple room. See example-sumimo-sionna.cc for the details.
#
# Usage: ./example-sumimo-sionna.sh [flags]     (works from any directory)
#   --antennas=N     antennas at the AP and at the station, 1-8 (default 2)
#   --speed=V        station speed in m/s; 0 = static, above 0 = random walk (default 0)
#   --simTime=T      simulated time in s; traffic starts at 1 s (default 10)
#   --snr=true       also write the mean SNR per 100 ms (default false)
#   --serverUrl=URL  running Sionna server (default tcp://localhost:5555)
#   --help           show this text
#
# Example: ./example-sumimo-sionna.sh --antennas=4 --speed=1 --snr=true
#
# Needs a running Sionna server; without one the run waits at "trying to connect".
# Results: <ns-3>/results/example-sumimo-sionna/throughput_4x4_1mps.csv (and
# snr_4x4_1mps.csv). Repeating a setup overwrites its files.

for option in "$@"; do
    if [[ $option == --help || $option == -h ]]; then
        sed -n '2,/^$/s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"
        exit 0
    fi
done

cd "$(dirname "${BASH_SOURCE[0]}")/../../.." || exit 1
./ns3 run --no-build ns3sionna-example-sumimo-sionna -- "$@"
