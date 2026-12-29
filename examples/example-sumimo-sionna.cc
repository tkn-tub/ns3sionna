/*
 * Copyright (c) 2024 Yannik Pilz, Zubow, Jan
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

// Minimal single-user MIMO example with Sionna ray tracing.
//
// One 802.11ax AP sends a saturated TCP downlink to one station. Both have N
// antennas. They stand 3 m apart in simple_room (6 m x 4 m x 2.5 m): AP at
// (1, 2, 1), station at (4, 2, 1). The station can optionally walk around.
//
// With 2--8 antennas every data frame is precoded with the singular value
// decomposition (SVD) of the current ray-traced channel, which is known
// perfectly at the sender. Minstrel-HT picks the MCS and 1..N spatial streams.
// With one antenna there is no precoding (SISO). 20 MHz on channel 40, 20 dBm,
// LDPC, 800 ns guard interval. The settings follow
// performance-sionna-sumimo-antenna-sweep.sh.
//
// Flags:
//   --antennas   antennas at the AP and at the station, 1--8 (default 2)
//   --speed      station speed in m/s; 0 = static, above 0 = random walk that
//                bounces off the walls (default 0)
//   --simTime    simulated time in s; traffic starts at 1 s (default 10)
//   --snr        also write the SNR file (default false)
//   --serverUrl  running Sionna server (default tcp://localhost:5555)
//   --help       print the flags and exit
//
// Results in results/example-sumimo-sionna/, e.g. for 2x2 and a static station:
//   throughput_2x2_0mps.csv  received TCP payload in Mbit/s per 100 ms
//   snr_2x2_0mps.csv         (--snr=true) per 100 ms: mean SNR of the data
//                            transmissions (A-MPDUs) the station received,
//                            and their number
// Repeating a setup overwrites its files. The mean goodput is printed at the end.
//
// A Sionna server must be running. Run it with
//   contrib/sionna/examples/example-sumimo-sionna.sh --antennas=4

#include "ns3/ampdu-subframe-header.h"
#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/sionna-helper.h"
#include "ns3/sionna-mimo-helper.h"
#include "ns3/sionna-mobility-model.h"
#include "ns3/sionna-propagation-cache.h"
#include "ns3/sionna-propagation-delay-model.h"
#include "ns3/sionna-propagation-loss-model.h"
#include "ns3/sionna-spectrum-propagation-loss-model.h"
#include "ns3/spectrum-module.h"
#include "ns3/spectrum-wifi-helper.h"
#include "ns3/ssid.h"
#include "ns3/wifi-module.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("ExampleSumimoSionna");

namespace
{
const double START_S = 1; // traffic start
double g_simTimeS = 10;
Ptr<PacketSink> g_sink;
uint64_t g_startBytes = 0, g_lastBytes = 0; // sink counter at traffic start / last report
Time g_lastReport;
double g_snrSumDb = 0; // data A-MPDUs since the last report
uint32_t g_snrCount = 0;
std::ofstream g_throughput, g_snr;

Ptr<SionnaPropagationCache> g_cache;
Ptr<SionnaSpectrumPropagationLossModel> g_spectrumModel;

// SVD precoding for the frame that 'sender' is about to transmit to 'receiver'.
// The stream count is the one Minstrel chose for this frame.
void
InstallSvd(Ptr<Node> sender, Ptr<Node> receiver, WifiConstPsduMap, WifiTxVector tx, double)
{
    if (tx.GetPreambleType() != WIFI_PREAMBLE_HE_SU)
    {
        return; // beacons and control frames are sent without precoding
    }
    const auto channel = g_cache->GetPropagationChannelMatrix(sender->GetObject<MobilityModel>(),
                                                              receiver->GetObject<MobilityModel>());
    // The SVD is expensive: redo it only when the channel or stream count changed.
    static std::map<uint32_t, std::pair<uint32_t, std::vector<std::complex<double>>>> installed;
    auto& last = installed[sender->GetId()];
    if (last.first == tx.GetNss() && last.second == channel.GetCoefficients())
    {
        return;
    }
    last = {tx.GetNss(), channel.GetCoefficients()};
    g_spectrumModel->SetPrecodingMatrix(
        sender->GetId(),
        MimoPrecodingMatrix::SingularValueDecomposition(channel, tx.GetNss(), MimoSvdPrecodingOptions{})
            .GetPrecodingMatrix());
}

void
AddSnr(Ptr<const Packet> packet, double snrLinear)
{
    Ptr<const Packet> mpdu = packet;
    AmpduSubframeHeader delimiter;
    if (packet->PeekHeader(delimiter) && delimiter.IsSignatureValid() && delimiter.GetLength() >= 24 &&
        packet->GetSize() >= 4u + delimiter.GetLength())
    {
        mpdu = packet->CreateFragment(4, delimiter.GetLength()); // first frame of an A-MPDU
    }
    WifiMacHeader header;
    if (mpdu->GetSize() >= 24 && mpdu->PeekHeader(header) > 0 && header.IsData())
    {
        g_snrSumDb += 10 * std::log10(snrLinear);
        ++g_snrCount;
    }
}

void
RxOk(Ptr<const Packet> packet, double snr, WifiMode, WifiPreamble)
{
    AddSnr(packet, snr);
}

// One row per 100 ms; the last interval may be shorter.
void
Report()
{
    const Time now = Simulator::Now();
    if (now > Seconds(START_S))
    {
        const uint64_t bytes = g_sink->GetTotalRx() - g_lastBytes;
        g_throughput << now.GetSeconds() << ','
                     << bytes * 8.0 / (now - g_lastReport).GetSeconds() / 1e6 << '\n';
        if (g_snr.is_open())
        {
            // "nan" if no data arrived in this interval
            g_snr << now.GetSeconds() << ','
                  << (g_snrCount ? g_snrSumDb / g_snrCount : std::nan("")) << ',' << g_snrCount
                  << '\n';
        }
    }
    else
    {
        g_startBytes = g_sink->GetTotalRx();
    }
    g_lastBytes = g_sink->GetTotalRx();
    g_lastReport = now;
    g_snrSumDb = 0;
    g_snrCount = 0;
    if (now < Seconds(g_simTimeS))
    {
        Simulator::Schedule(std::min(MilliSeconds(100), Seconds(g_simTimeS) - now), &Report);
    }
}
} // namespace

int
main(int argc, char* argv[])
{
    uint32_t antennas = 2;
    double speed = 0;
    bool logSnr = false;
    std::string serverUrl = "tcp://localhost:5555";
    std::string apartmentRis;

    CommandLine cmd(__FILE__);
    cmd.AddValue("antennas", "Antennas at the AP and at the station, 1--8", antennas);
    cmd.AddValue("speed", "Station speed in m/s; 0 = static, above 0 = random walk", speed);
    cmd.AddValue("simTime", "Simulated time in s; traffic starts at 1 s", g_simTimeS);
    cmd.AddValue("snr", "Also write the mean SNR per 100 ms", logSnr);
    cmd.AddValue("serverUrl", "Running Sionna server", serverUrl);
    cmd.AddValue("apartmentRis", "Apartment comparison mode: off or on (requires external apartment scene)", apartmentRis);
    cmd.Parse(argc, argv);
    NS_ABORT_MSG_UNLESS(antennas >= 1 && antennas <= 8, "antennas must be 1--8");
    NS_ABORT_MSG_UNLESS(speed >= 0, "speed must not be negative");
    NS_ABORT_MSG_UNLESS(g_simTimeS > START_S, "simTime must be larger than the 1 s traffic start");

    const uint32_t channelWidth = 20;
    const bool apartment = !apartmentRis.empty();
    NS_ABORT_MSG_IF(apartment && (apartmentRis != "off" && apartmentRis != "on"),
                    "Use --apartmentRis=off or --apartmentRis=on");
    NS_ABORT_MSG_IF(apartment && (antennas != 1 || speed != 0), "The apartment comparison uses static SISO");
    const double txPowerDbm = apartment ? -8.0 : 20.0;
    const double noiseFigureDb = 7;
    RngSeedManager::SetSeed(1);
    Config::SetDefault("ns3::TcpL4Protocol::SocketType", TypeIdValue(TypeId::LookupByName("ns3::TcpCubic")));
    Config::SetDefault("ns3::TcpSocket::SegmentSize", UintegerValue(1472));

    NodeContainer staNode, apNode;
    staNode.Create(1);
    apNode.Create(1);

    // Ray-traced channel: the Sionna server computes the per-subcarrier channel
    // between every pair of AP and station antennas.
    SionnaHelper sionnaHelper(apartment ? "apartment/apartment.xml" : "simple_room/simple_room.xml",
                              serverUrl);
    g_cache = CreateObject<SionnaPropagationCache>();
    g_cache->SetSionnaHelper(sionnaHelper);

    auto spectrumChannel = CreateObject<MultiModelSpectrumChannel>();
    auto lossModel = CreateObject<SionnaPropagationLossModel>();
    lossModel->SetPropagationCache(g_cache);
    spectrumChannel->AddPropagationLossModel(lossModel);
    g_spectrumModel = CreateObject<SionnaSpectrumPropagationLossModel>();
    g_spectrumModel->SetPropagationCache(g_cache);
    spectrumChannel->AddSpectrumPropagationLossModel(g_spectrumModel);
    auto delayModel = CreateObject<SionnaPropagationDelayModel>();
    delayModel->SetPropagationCache(g_cache);
    spectrumChannel->SetPropagationDelayModel(delayModel);

    // Antennas: the same linear array with half-wavelength spacing on both sides.
    SionnaMimoConfiguration mimo;
    mimo.mode = antennas == 1 ? SionnaMimoMode::SISO : SionnaMimoMode::SU_MIMO_SPATIAL_MULTIPLEXING;
    mimo.effectiveSinrModel = SionnaMimoEffectiveSinrModel::MEAN_UNCODED_BER;
    mimo.txArray.numRows = mimo.rxArray.numRows = 1;
    mimo.txArray.numColumns = mimo.rxArray.numColumns = antennas;
    mimo.txArray.horizontalSpacing = mimo.rxArray.horizontalSpacing = 0.5;
    mimo.txArray.verticalSpacing = mimo.rxArray.verticalSpacing = 0.5;
    mimo.numTxAntennas = mimo.numRxAntennas = mimo.maxNss = antennas;
    mimo.receiverNoiseFigureDb = noiseFigureDb;
    if (antennas > 1)
    {
        // Placeholder of the right size; InstallSvd replaces it before every data frame.
        const auto bins = getFFTSize(WIFI_STANDARD_80211ax, channelWidth) * SionnaHelper::GUARD_MULTIPLIER;
        std::vector<std::complex<double>> identity(antennas * antennas);
        for (uint32_t i = 0; i < antennas; ++i)
        {
            identity[i * antennas + i] = 1;
        }
        mimo.precodingMatrix = MimoPrecodingMatrix::FrequencyFlat(bins, antennas, antennas, identity);
    }
    SpectrumWifiPhyHelper apPhy, staPhy;
    SionnaMimoHelper(mimo).Apply(sionnaHelper, apPhy, staPhy, g_spectrumModel);
    for (auto* phy : {&apPhy, &staPhy})
    {
        phy->SetChannel(spectrumChannel);
        phy->SetErrorRateModel("ns3::NistErrorRateModel");
        phy->Set("TxPowerStart", DoubleValue(txPowerDbm));
        phy->Set("TxPowerEnd", DoubleValue(txPowerDbm));
        phy->Set("ChannelSettings", StringValue("{40, 20, BAND_5GHZ, 0}"));
    }

    // 802.11ax with Minstrel-HT on both sides; RTS/CTS off.
    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211ax);
    wifi.ConfigHeOptions("GuardInterval", TimeValue(NanoSeconds(800)));
    wifi.ConfigHtOptions("LdpcSupported", BooleanValue(true));
    wifi.SetRemoteStationManager("ns3::MinstrelHtWifiManager",
                                 "UseLatestAmendmentOnly", BooleanValue(true),
                                 "RtsCtsThreshold", UintegerValue(999999));
    WifiMacHelper mac;
    const Ssid ssid("ns-3-ssid");
    mac.SetType("ns3::StaWifiMac", "Ssid", SsidValue(ssid), "ActiveProbing", BooleanValue(true));
    NetDeviceContainer staDevice = wifi.Install(staPhy, mac, staNode);
    mac.SetType("ns3::ApWifiMac",
                "Ssid", SsidValue(ssid),
                "BeaconInterval", TimeValue(MicroSeconds(102400)),
                "EnableBeaconJitter", BooleanValue(false));
    NetDeviceContainer apDevice = wifi.Install(apPhy, mac, apNode);
    wifi.AssignStreams(NetDeviceContainer(apDevice, staDevice), 2000000);

    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::SionnaMobilityModel"); // static
    mobility.Install(apNode);
    if (speed > 0)
    {
        mobility.SetMobilityModel("ns3::SionnaMobilityModel",
                                  "Model", EnumValue(SionnaMobilityModel::MODEL_RANDOM_WALK),
                                  "Speed", StringValue("ns3::ConstantRandomVariable[Constant=" +
                                                       std::to_string(speed) + "]"));
    }
    mobility.Install(staNode);
    mobility.AssignStreams(NodeContainer(apNode, staNode), 1000000);
    apNode.Get(0)->GetObject<MobilityModel>()->SetPosition(apartment ? Vector(-1, 0.5, 1.5) : Vector(1, 2, 1));
    staNode.Get(0)->GetObject<MobilityModel>()->SetPosition(apartment ? Vector(-3.75, 2.75, 1.5) : Vector(4, 2, 1));

    auto apWifiPhy = DynamicCast<WifiNetDevice>(apDevice.Get(0))->GetPhy();
    auto staWifiPhy = DynamicCast<WifiNetDevice>(staDevice.Get(0))->GetPhy();
    if (antennas > 1)
    {
        // Downlink data and the station's TCP ACKs are both precoded.
        apWifiPhy->TraceConnectWithoutContext(
            "PhyTxPsduBegin", MakeBoundCallback(&InstallSvd, apNode.Get(0), staNode.Get(0)));
        staWifiPhy->TraceConnectWithoutContext(
            "PhyTxPsduBegin", MakeBoundCallback(&InstallSvd, staNode.Get(0), apNode.Get(0)));
    }

    // TCP downlink: an always-on sender on the AP, a sink on the station.
    InternetStackHelper internet;
    internet.Install(apNode);
    internet.Install(staNode);
    Ipv4AddressHelper address;
    address.SetBase("10.1.1.0", "255.255.255.0");
    const Ipv4InterfaceContainer staInterface = address.Assign(staDevice);
    address.Assign(apDevice);

    PacketSinkHelper sinkHelper("ns3::TcpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), 9));
    ApplicationContainer sink = sinkHelper.Install(staNode);
    g_sink = StaticCast<PacketSink>(sink.Get(0));
    OnOffHelper sender("ns3::TcpSocketFactory", InetSocketAddress(staInterface.GetAddress(0), 9));
    sender.SetAttribute("PacketSize", UintegerValue(1472));
    sender.SetAttribute("OnTime", StringValue("ns3::ConstantRandomVariable[Constant=1]"));
    sender.SetAttribute("OffTime", StringValue("ns3::ConstantRandomVariable[Constant=0]"));
    sender.SetAttribute("DataRate", DataRateValue(DataRate("1000Mb/s")));
    ApplicationContainer source = sender.Install(apNode);
    sink.Start(Seconds(0));
    source.Start(Seconds(START_S));
    source.Stop(Seconds(g_simTimeS));
    Simulator::Schedule(Seconds(START_S), &Report);

    // Result files, named after the setup.
    const std::filesystem::path out("results/example-sumimo-sionna");
    std::filesystem::create_directories(out);
    std::ostringstream setup;
    setup << antennas << 'x' << antennas << '_' << speed << "mps.csv";
    g_throughput.open(out / ("throughput_" + setup.str()));
    NS_ABORT_MSG_UNLESS(g_throughput, "cannot write to " << out);
    g_throughput << "Time_s,Throughput_Mbps\n";
    if (logSnr)
    {
        g_snr.open(out / ("snr_" + setup.str()));
        NS_ABORT_MSG_UNLESS(g_snr, "cannot write to " << out);
        g_snr << "Time_s,MeanSNR_dB,DataAmpdus\n";
        staWifiPhy->GetState()->TraceConnectWithoutContext("RxOk", MakeCallback(&RxOk));
        staWifiPhy->GetState()->TraceConnectWithoutContext("RxError", MakeCallback(&AddSnr));
    }

    sionnaHelper.Configure(get_center_freq(apDevice.Get(0)),
                           channelWidth,
                           getFFTSize(WIFI_STANDARD_80211ax, channelWidth),
                           getSubcarrierSpacing(WIFI_STANDARD_80211ax),
                           apartment ? 1000 : 0);
    sionnaHelper.SetMode(2);     // point-to-multipoint ray tracing
    sionnaHelper.SetSubMode(16); // ray-tracing depth
    if (apartment)
    {
        sionnaHelper.ConfigureTransmitArray(1, 1, 0.5, 0.5, "iso", "V");
        sionnaHelper.ConfigureReceiveArray(1, 1, 0.5, 0.5, "iso", "V");
    }
    if (apartmentRis == "on")
    {
        // A 20×20 panel mounted 3 cm in front of the south-facing wall beside the doorway.
        sionnaHelper.ConfigurePassiveIrs(Vector(-2.6, 3.452, 1.6), -90, 0, 0,
                                         20, 20, 0.025, 0.025, std::vector<double>(400, 0.0), 0.8);
    }
    sionnaHelper.Start();
    if (apartmentRis == "on")
    {
        sionnaHelper.FocusPassiveIrs(apNode.Get(0), staNode.Get(0));
    }
    Simulator::Stop(Seconds(g_simTimeS) + NanoSeconds(1)); // include the final report
    Simulator::Run();

    std::cout << antennas << 'x' << antennas << ", " << speed << " m/s: "
              << (g_lastBytes - g_startBytes) * 8.0 / (g_simTimeS - START_S) / 1e6
              << " Mbit/s mean TCP goodput\nResults: " << (out / ("throughput_" + setup.str())).string()
              << (logSnr ? " and snr_" + setup.str() : "") << std::endl;

    Simulator::Destroy();
    sionnaHelper.Destroy();
    return 0;
}
