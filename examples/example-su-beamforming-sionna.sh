#!/bin/bash
# SU beamforming sweep: AP with 1 to 8 antennas, one station (see the .cc).
# Needs a running Sionna server; results go to results/example-su-beamforming-sionna.

cd "$(dirname "$0")/../../.." || exit 1


for antennas in 1 2 3 4 5 6 7 8; do
    ./ns3 run --no-build "ns3sionna-example-su-beamforming-sionna --apAntennas=$antennas" -- "$@" || exit 1
done
