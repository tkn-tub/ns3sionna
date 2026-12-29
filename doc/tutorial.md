# Tutorial: SISO, 2×2 SU-MIMO and downlink MU-MIMO

Run three live IEEE 802.11ax simulations on the bundled `simple_room` scene.
Start with a single TCP link, enable a second antenna port at each end, then
run a downlink scheduler with four single-antenna stations. The commands
use the example executables from the [installation and quick-start guide](quick-start.md).

## Start the ray-tracing server

Activate the Python environment from the quick start. From the ns-3.40
root, open a terminal for the server and run:

```bash
cd contrib/sionna/model/ns3sionna
python -u ns3sionna_router.py --bind tcp://127.0.0.1:5555 --rt-fast
```

Wait for `Sionna ROUTER ready at tcp://127.0.0.1:5555`. Leave this terminal
running while you run the three clients. Start with port 5555 free. Each RT
worker reports its backend when a client connects. The recorded tutorial run
used `cuda_ad_mono_polarized`.
The example uses a fast ray-tracing profile for a short demonstration.

In a second terminal at the ns-3.40 root, create a fresh output directory:

```bash
mkdir -p results
OUT=$(mktemp -d "$PWD/results/mimo-tutorial.XXXXXX")
mkdir "$OUT/siso" "$OUT/su"
```

## 1. Run a SISO link

```bash
./ns3 run --no-build --cwd "$OUT/siso" ns3sionna-example-sumimo-sionna -- \
  --antennas=1 --simTime=2 --snr=true
```

The example sends TCP from a fixed AP to a fixed station. Traffic starts
at one second. Look for positive `1x1 ... mean TCP goodput` in the console.
The CSV files are in `$OUT/siso/results/example-sumimo-sionna/`.
`throughput_1x1_0mps.csv` records received TCP payload in Mbit/s per
100 ms. `snr_1x1_0mps.csv` reports the mean SNR and data-aggregate count
per interval. An interval with no data samples can have an empty SNR value.

## 2. Run the same link with 2×2 SU-MIMO

```bash
./ns3 run --no-build --cwd "$OUT/su" ns3sionna-example-sumimo-sionna -- \
  --antennas=2 --simTime=2 --snr=true
```

Check for positive `2x2 ... mean TCP goodput` and the corresponding
`throughput_2x2_0mps.csv` and `snr_2x2_0mps.csv` in the SU output
directory. The example uses SVD precoding with the stream count selected
by Minstrel for each HE SU transmission. The `2x2` label describes the
antenna ports. Its CSV goodput alone cannot identify the NSS of a PPDU.

In the complete example, the following configuration sets the array
dimensions and the maximum stream count before the Wi-Fi devices are
installed. The example also sets the receiver noise figure and prepares
the initial precoder before it calls `Apply`.

```cpp
// From examples/example-sumimo-sionna.cc.
mimo.txArray.numColumns = mimo.rxArray.numColumns = antennas;
mimo.numTxAntennas = mimo.numRxAntennas = mimo.maxNss = antennas;
SpectrumWifiPhyHelper apPhy, staPhy;
SionnaMimoHelper(mimo).Apply(sionnaHelper, apPhy, staPhy, g_spectrumModel);
```

To inspect the chosen NSS in your own simulation, use `tx.GetNss()` on
the `WifiTxVector` in the AP's `PhyTxPsduBegin` callback. The example's
`InstallSvd` callback shows the full signature and the HE SU preamble
check. [SU example source](../examples/example-sumimo-sionna.cc)

## 3. Run downlink MU-MIMO

Keep the same server running. Use an AP with four antenna ports and four
one-antenna stations. The coordinates below are the fixed placement for
this tutorial. The AP uses ZF precoding, fixed grouping and ideal CSI rate
selection. UDP supplies the downlink load for this scheduler demonstration.

```bash
BUILD=false START_SERVER=false RATE_CONTROL=ideal MU_GROUPING=fixed \
TRANSPORT=udp SIMULATION_TIME_SECONDS=2 \
ENVIRONMENT=simple_room/simple_room.xml AP_POSITION=3,2,2 \
STA_POSITIONS='4,3,1;4,1,1;2,1,1;2,3,1' \
OUTPUT_DIR="$OUT/dl-mu" RUN_TIMEOUT_SECONDS=120 \
bash contrib/sionna/examples/performance-sionna-mumimo-monolith.sh
```

The outputs are in `$OUT/dl-mu/run/stas-4/`. Check both summaries:

```bash
cat "$OUT/dl-mu/run/stas-4/summary.csv"
cat "$OUT/dl-mu/run/stas-4/mu_summary.csv"
```

- `summary.csv` has four station rows. Check `ReceivedBytes` and
  `MeanGoodput_Mbps` for every station.
- `mu_summary.csv` should have `ConfiguredMuUsers=4` and a positive
  `MuPpdusConfiguredUsers`. The latter counts PPDUs serving the
  configured four-user group. `SuHePpdus` also counts transmissions
  using the HE SU fallback.
- `mu_group_sizes.csv` gives the PPDU count for each observed MU group
  size. `throughput_results.csv` gives the per-station time series.

The example binds the stations and a live CSI provider to the AP scheduler.
The following fragment shows the fixed-group, ideal-CSI variant of its
installation call. The complete example constructs the bindings, the
provider and the spectrum model.

```cpp
auto scheduler = SionnaMimoHelper(mimo).InstallDownlink(
    apDevice, bindings, spectrumLossModel, provider,
    SionnaMimoDownlinkScheduling::MU, diagnostics.SchedulerCallback(),
    SionnaMimoDownlinkRateControl::IDEAL_CSI);
```

The reference run on an H100 produced 59.9 and 68.2 Mbit/s mean TCP
goodput in the two single-link examples. The MU run served all four
stations and recorded 176 four-user MU PPDUs. These values describe that
run. The TCP and UDP examples demonstrate different traffic and
scheduler configurations. [DL MU example source](../examples/performance-sionna-mumimo-monolith.cc)

When finished, interrupt the server with Ctrl+C in its terminal. For
more control over precoding, feedback or the PHY diagnostics, see the
[MIMO PHY reference](mimo-phy.md) and the [DL MU runner guide](../examples/performance-sionna-mumimo-monolith.md).
