#include "ns3/applications-module.h"
#include "ns3/cfr-tag.h"
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/sionna-helper.h"
#include "ns3/sionna-propagation-cache.h"
#include "ns3/sionna-propagation-delay-model.h"
#include "ns3/sionna-propagation-loss-model.h"
#include "ns3/sionna-spectrum-propagation-loss-model.h"
#include "ns3/spectrum-module.h"
#include "ns3/wifi-spectrum-signal-parameters.h"
#include "ns3/wifi-module.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <vector>

using namespace ns3;

namespace
{
constexpr uint32_t StaCount = 5;
constexpr uint32_t PedestrianCount = 10;
constexpr double PersonCenter = 0.8561;
constexpr uint32_t ChannelBins = 1024;
constexpr uint32_t ExportBins = 64;
constexpr double TrafficStart = 1.0;
constexpr uint32_t CoherenceMs = 1;
constexpr double TxPowerDbm = 20;
constexpr double NoiseFigureDb = 7;

struct StationTrace
{
    std::ofstream csi;
    uint64_t received = 0;
    uint64_t samples = 0;
    std::vector<double> referenceSnrDb;
};

void
OpenCsiTrace(std::ofstream& stream, const std::filesystem::path& path, const char* timeColumn)
{
    stream.open(path);
    NS_ABORT_MSG_UNLESS(stream, "Could not open CSI output " << path);
    stream << std::setprecision(10) << timeColumn << ",wb_loss_db";
    for (uint32_t tone = 0; tone < ExportBins; ++tone)
    {
        stream << ",real_" << tone << ",imag_" << tone;
    }
    stream << '\n';
}

void
WriteCsiCoefficients(std::ofstream& stream, const std::vector<std::complex<double>>& channel)
{
    // The occupied 80 MHz lies between two FFT-sized guard bands.
    for (uint32_t tone = 0; tone < ExportBins; ++tone)
    {
        const auto coefficient = channel[ChannelBins + (ChannelBins / ExportBins) / 2 +
                                         tone * (ChannelBins / ExportBins)];
        stream << ',' << coefficient.real() << ',' << coefficient.imag();
    }
    stream << '\n';
}

void
WriteCsi(std::ofstream& stream,
         Time timestamp,
         double widebandLossDb,
         const std::vector<std::complex<double>>& channel)
{
    stream << timestamp.GetNanoSeconds() << ',' << widebandLossDb;
    WriteCsiCoefficients(stream, channel);
}

void
RecordSnr(StationTrace& trace, double widebandLossDb)
{
    // Wideband SNR reference, before interference or per-tone PHY processing.
    const double noiseDbm = 10 * std::log10(1.380649e-23 * 290 * 80e6 * 1000) + NoiseFigureDb;
    trace.referenceSnrDb.push_back(TxPowerDbm - widebandLossDb - noiseDbm);
}

void
CountPacket(StationTrace* trace, Ptr<const Packet>, const Address&)
{
    ++trace->received;
}

void
RecordPacket(StationTrace* trace, Ptr<const Packet> packet, const Address&)
{
    ++trace->received;
    CFRTag tag;
    if (!packet->PeekPacketTag(tag))
    {
        return;
    }
    const auto channel = tag.GetComplexes();
    // The full 80 MHz SISO grid includes two guard bands and the legacy sentinel.
    if (channel.size() != 3 * ChannelBins + 1)
    {
        return;
    }

    WriteCsi(trace->csi, Simulator::Now(), tag.GetPathloss(), channel);
    ++trace->samples;
    RecordSnr(*trace, tag.GetPathloss());
}

struct BroadcastCapture
{
    Ptr<SionnaSpectrumPropagationLossModel> loss;
    Ptr<const MobilityModel> transmitter;
    std::vector<Ptr<const MobilityModel>> receivers;
    Mac48Address apAddress;
    std::map<uint32_t, StationTrace*> traces;
    std::map<uint64_t, Time> transmitted;
    std::set<std::pair<uint64_t, uint32_t>> captured;
    std::ofstream txLog;

    void OnTransmit(Ptr<SpectrumSignalParameters> params)
    {
        const auto signal = DynamicCast<WifiSpectrumSignalParameters>(params);
        if (!signal || !signal->ppdu)
        {
            return;
        }
        const auto psdu = signal->ppdu->GetPsdu();
        if (!psdu || !psdu->GetHeader(0).IsData() || !psdu->GetAddr1().IsBroadcast() ||
            psdu->GetAddr2() != apAddress)
        {
            return;
        }
        const auto ppduId = signal->ppdu->GetUid();
        const Time now = Simulator::Now();
        if (!transmitted.emplace(ppduId, now).second)
        {
            return;
        }
        const auto txVector = signal->ppdu->GetTxVector();
        NS_ABORT_MSG_UNLESS(txVector.GetPreambleType() == WIFI_PREAMBLE_HE_SU &&
                                txVector.GetMode().GetMcsValue() == 0 &&
                                signal->ppdu->GetTxChannelWidth() == 80,
                            "Expected HE-SU MCS 0 over 80 MHz for a Munich broadcast");
        txLog << ppduId << ',' << now.GetNanoSeconds() << ',' << signal->ppdu->GetTxChannelWidth()
              << ',' << txVector.GetMode().GetUniqueName() << '\n';
        loss->PrepareBroadcastCsi(ppduId, transmitter, receivers);
    }

    void OnCsi(uint64_t ppduId, uint32_t receiverId, const SionnaChannelSample& sample)
    {
        const auto txTime = transmitted.at(ppduId);
        NS_ABORT_MSG_UNLESS(sample.timestamp == txTime && sample.channel.GetNumRxAntennas() == 1 &&
                                sample.channel.GetNumTxAntennas() == 1 &&
                                sample.channel.GetNumSubcarriers() == 3 * ChannelBins,
                            "Expected a fresh full-band SISO sample at PPDU transmission time");
        if (!captured.emplace(ppduId, receiverId).second)
        {
            return;
        }
        auto& trace = *traces.at(receiverId);
        trace.csi << sample.timestamp.GetNanoSeconds() << ',' << ppduId << ',' << receiverId << ','
                  << txTime.GetNanoSeconds() << ',' << Simulator::Now().GetNanoSeconds() << ','
                  << sample.widebandLossDb;
        WriteCsiCoefficients(trace.csi, sample.channel.GetCoefficients());
        ++trace.samples;
        RecordSnr(trace, sample.widebandLossDb);
    }
};

struct Walk
{
    bool carriesSta;
    double speed;
    Vector start;
    Vector end;
};
} // namespace

int
main(int argc, char** argv)
{
    std::string layout = "contrib/sionna/examples/munich-crowd-layout.txt";
    std::string serverUrl = "tcp://127.0.0.1:5555";
    double duration = 30;
    uint32_t packetSize = 32;
    bool broadcastCsi = false;
    bool periodicCsi = false;
    bool udpTraffic = true;
    std::string output = "results/munich-crowd";
    CommandLine cmd(__FILE__);
    cmd.AddValue("layout", "AP position and pedestrian corridors in meters", layout);
    cmd.AddValue("serverUrl", "Sionna ZeroMQ endpoint", serverUrl);
    cmd.AddValue("simTime", "Simulation stop time in seconds", duration);
    cmd.AddValue("packetSize", "UDP payload size in bytes", packetSize);
    cmd.AddValue("outputDir", "Output directory for per-STA CSI traces", output);
    cmd.AddValue("periodicCsi", "Capture the ideal AP-to-STA channel every 1 ms", periodicCsi);
    cmd.AddValue("broadcastCsi", "Send one 1-kHz HE broadcast stream and trace receiver CSI", broadcastCsi);
    cmd.AddValue("udpTraffic", "Enable the five UDP streams", udpTraffic);
    cmd.Parse(argc, argv);
    NS_ABORT_MSG_IF(broadcastCsi && periodicCsi, "Select either broadcast CSI or ideal periodic CSI");
    NS_ABORT_MSG_IF(!std::isfinite(duration) || duration <= ((udpTraffic || broadcastCsi) ? TrafficStart : 0) ||
                        duration > 3600,
                    "Use 1 < simTime <= 3600 with UDP, or 0 < simTime <= 3600 without UDP");
    NS_ABORT_MSG_IF(packetSize < 12 || packetSize > 1472, "Use 12 to 1472 bytes per UDP payload");

    std::ifstream positions(layout);
    std::string kind;
    Vector apPosition;
    NS_ABORT_MSG_UNLESS((positions >> kind >> apPosition.x >> apPosition.y >> apPosition.z) &&
                            kind == "ap",
                        "Expected an AP position in " << layout);
    NS_ABORT_MSG_UNLESS(std::isfinite(apPosition.x) && std::isfinite(apPosition.y) &&
                            std::isfinite(apPosition.z),
                        "AP coordinates must be finite");
    std::vector<Walk> walks;
    uint32_t attachedCount = 0;
    while (positions >> kind)
    {
        Walk walk{kind == "sta", 0, Vector(0, 0, PersonCenter), Vector(0, 0, PersonCenter)};
        NS_ABORT_MSG_UNLESS((kind == "sta" || kind == "pedestrian") &&
                                (positions >> walk.speed >> walk.start.x >> walk.start.y >>
                                 walk.end.x >> walk.end.y),
                            "Invalid pedestrian row in " << layout);
        const double length = CalculateDistance(walk.start, walk.end);
        NS_ABORT_MSG_UNLESS(std::isfinite(walk.speed) && walk.speed > 0 &&
                                std::isfinite(length) && length >= 1 && walk.speed <= 3,
                            "Use walking speeds in (0, 3] m/s and corridors at least 1 m long");
        attachedCount += walk.carriesSta;
        walks.push_back(walk);
    }
    NS_ABORT_MSG_IF(attachedCount != StaCount || walks.size() != StaCount + PedestrianCount,
                    "Expected five people carrying STAs and ten passive pedestrians");

    NodeContainer ap;
    NodeContainer stations;
    ap.Create(1);
    stations.Create(StaCount);
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::SionnaMobilityModel");
    mobility.Install(ap);
    mobility.Install(stations);
    ap.Get(0)->GetObject<MobilityModel>()->SetPosition(apPosition);

    SionnaHelper sionna("munich/munich.xml", serverUrl);
    sionna.SetMode(SionnaHelper::MODE_P2MP);
    sionna.SetSubMode(SionnaHelper::SUB_MODE_IGNORED);
    sionna.Configure(5210, 80, ChannelBins, 78125, CoherenceMs);
    sionna.ConfigureTransmitArray(1, 1, 0.5, 0.5, "iso", "V");
    sionna.ConfigureReceiveArray(1, 1, 0.5, 0.5, "iso", "V");

    uint32_t station = 0;
    for (uint32_t i = 0; i < walks.size(); ++i)
    {
        const auto& walk = walks[i];
        SionnaHelper::SionnaPassiveObject person;
        person.id = 1000000 + i;
        person.animationManifest = "../simple_room/meshes/human_walk/human_walk_animation.json";
        person.speed = walk.speed;
        person.alignToHeading = true;
        const double legSeconds = CalculateDistance(walk.start, walk.end) / walk.speed;
        const auto legs = static_cast<uint32_t>(std::ceil(duration / legSeconds));
        for (uint32_t step = 0; step <= legs; ++step)
        {
            person.waypoints.emplace_back(step % 2 == 0 ? walk.start : walk.end, 0.0);
        }
        if (walk.carriesSta)
        {
            auto node = stations.Get(station++);
            // Mount the radio just above the head to reduce blockage by its carrier.
            const Vector offset(0.16, 0, 0.98);
            const auto displacement = walk.end - walk.start;
            const double length = CalculateDistance(walk.start, walk.end);
            node->GetObject<MobilityModel>()->SetPosition(
                walk.start + Vector(offset.x * displacement.x / length,
                                    offset.x * displacement.y / length,
                                    offset.z));
            person.attachments.push_back({node->GetId(), offset, true});
        }
        sionna.AddPassiveObject(person);
    }

    auto cache = CreateObject<SionnaPropagationCache>();
    cache->SetSionnaHelper(sionna);
    cache->SetOptimize(false);
    std::vector<uint32_t> stationIds;
    for (auto node = stations.Begin(); node != stations.End(); ++node)
    {
        stationIds.push_back((*node)->GetId());
    }
    cache->ConfigureReciprocalStar(ap.Get(0)->GetId(), stationIds);
    auto channel = CreateObject<MultiModelSpectrumChannel>();
    auto loss = CreateObject<SionnaPropagationLossModel>();
    loss->SetPropagationCache(cache);
    channel->AddPropagationLossModel(loss);
    auto cfr = CreateObject<SionnaSpectrumPropagationLossModel>();
    cfr->SetPropagationCache(cache);
    cfr->SetReceiverNoiseFigureDb(NoiseFigureDb);
    channel->AddSpectrumPropagationLossModel(cfr);
    auto delay = CreateObject<SionnaPropagationDelayModel>();
    delay->SetPropagationCache(cache);
    channel->SetPropagationDelayModel(delay);

    SpectrumWifiPhyHelper phy;
    phy.SetChannel(channel);
    phy.Set("ChannelSettings", StringValue("{42, 80, BAND_5GHZ, 0}"));
    phy.Set("TxPowerStart", DoubleValue(TxPowerDbm));
    phy.Set("TxPowerEnd", DoubleValue(TxPowerDbm));
    phy.Set("RxNoiseFigure", DoubleValue(NoiseFigureDb));
    phy.SetErrorRateModel("ns3::NistErrorRateModel");

    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211ax);
    wifi.SetRemoteStationManager("ns3::IdealWifiManager");
    WifiMacHelper mac;
    Ssid ssid("munich-crowd");
    mac.SetType("ns3::StaWifiMac", "Ssid", SsidValue(ssid), "ActiveProbing", BooleanValue(true));
    auto staDevices = wifi.Install(phy, mac, stations);
    if (broadcastCsi)
    {
        wifi.SetRemoteStationManager("ns3::IdealWifiManager",
                                     "NonUnicastMode",
                                     StringValue("HeMcs0"));
    }
    mac.SetType("ns3::ApWifiMac", "Ssid", SsidValue(ssid));
    auto apDevice = wifi.Install(phy, mac, ap);

    InternetStackHelper stack;
    stack.Install(ap);
    stack.Install(stations);
    Ipv4AddressHelper address;
    address.SetBase("10.1.1.0", "255.255.255.0");
    auto staAddresses = address.Assign(staDevices);
    address.Assign(apDevice);

    const std::filesystem::path outputDir(output);
    std::filesystem::create_directories(outputDir);
    constexpr uint16_t port = 9000;
    PacketSinkHelper sinkHelper("ns3::UdpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), port));
    auto sinks = sinkHelper.Install(stations);
    sinks.Start(Seconds(0));
    std::array<StationTrace, StaCount> traces;
    std::array<Ptr<UdpClient>, StaCount> sources;
    std::array<std::ofstream, StaCount> periodicTraces;
    std::array<Ptr<const MobilityModel>, StaCount> receiverMobility;
    BroadcastCapture broadcast;
    if (broadcastCsi)
    {
        broadcast.loss = cfr;
        broadcast.transmitter = ap.Get(0)->GetObject<MobilityModel>();
        broadcast.apAddress = Mac48Address::ConvertFrom(apDevice.Get(0)->GetAddress());
        broadcast.txLog.open(outputDir / "broadcast-ppdus.csv");
        NS_ABORT_MSG_UNLESS(broadcast.txLog, "Could not open broadcast PPDU log");
        broadcast.txLog << "ppdu_id,tx_time_ns,width_mhz,mode\n";
        NS_ABORT_MSG_UNLESS(channel->TraceConnectWithoutContext(
                                "TxSigParams", MakeCallback(&BroadcastCapture::OnTransmit, &broadcast)),
                            "Could not connect broadcast transmit trace");
        NS_ABORT_MSG_UNLESS(cfr->TraceConnectWithoutContext(
                                "BroadcastCsiRx", MakeCallback(&BroadcastCapture::OnCsi, &broadcast)),
                            "Could not connect receiver CSI trace");
    }
    for (uint32_t i = 0; i < StaCount; ++i)
    {
        auto& trace = traces[i];
        const std::string prefix = "sta-" + std::to_string(i + 1);
        if (broadcastCsi)
        {
            OpenCsiTrace(trace.csi, outputDir / (prefix + "-broadcast-csi.csv"),
                         "csi_time_ns,ppdu_id,rx_node_id,tx_time_ns,rx_time_ns");
            broadcast.receivers.push_back(stations.Get(i)->GetObject<MobilityModel>());
            broadcast.traces.emplace(stations.Get(i)->GetId(), &trace);
            sinks.Get(i)->TraceConnectWithoutContext("Rx", MakeBoundCallback(&CountPacket, &trace));
        }
        else
        {
            OpenCsiTrace(trace.csi, outputDir / (prefix + "-csi.csv"), "rx_time_ns");
            sinks.Get(i)->TraceConnectWithoutContext("Rx", MakeBoundCallback(&RecordPacket, &trace));
        }
        if (periodicCsi)
        {
            receiverMobility[i] = stations.Get(i)->GetObject<MobilityModel>();
            OpenCsiTrace(periodicTraces[i], outputDir / (prefix + "-periodic-csi.csv"), "sample_time_ns");
        }
        if (udpTraffic && !broadcastCsi)
        {
            UdpClientHelper source(staAddresses.GetAddress(i), port);
            source.SetAttribute("PacketSize", UintegerValue(packetSize));
            source.SetAttribute("Interval", TimeValue(MilliSeconds(1)));
            source.SetAttribute("MaxPackets", UintegerValue(3600000));
            auto app = source.Install(ap.Get(0));
            sources[i] = StaticCast<UdpClient>(app.Get(0));
            app.Start(Seconds(TrafficStart) + MicroSeconds(200 * i));
        }
    }

    const Time stop = Seconds(duration);
    const Time interval = MilliSeconds(1);
    const auto transmitterMobility = ap.Get(0)->GetObject<MobilityModel>();
    uint64_t capturedEpochs = 0;
    std::function<void()> captureCsi = [&]() {
        const Time now = Simulator::Now();
        for (uint32_t i = 0; i < StaCount; ++i)
        {
            // The first missing link triggers a P2MP request. Its reply fills
            // the cache for every STA at this timestamp.
            const auto sample = cache->GetPropagationChannelSample(transmitterMobility,
                                                                   receiverMobility[i],
                                                                   /* requireCurrentTime */ true);
            NS_ABORT_MSG_IF(sample.timestamp != now || sample.channel.GetNumRxAntennas() != 1 ||
                                sample.channel.GetNumTxAntennas() != 1 ||
                                sample.channel.GetNumSubcarriers() != 3 * ChannelBins,
                            "Unexpected periodic SISO CSI for STA " << i + 1);
            WriteCsi(periodicTraces[i], sample.timestamp, sample.widebandLossDb,
                     sample.channel.GetCoefficients());
        }
        ++capturedEpochs;
        if (now + interval < stop)
        {
            Simulator::Schedule(interval, captureCsi);
        }
    };
    Ptr<Socket> broadcastSocket;
    uint64_t broadcastOffered = 0;
    std::function<void()> sendBroadcast = [&]() {
        NS_ABORT_MSG_IF(broadcastSocket->Send(Create<Packet>(packetSize)) != static_cast<int>(packetSize),
                        "One of the offered UDP broadcasts was rejected by the socket");
        ++broadcastOffered;
        if (Simulator::Now() + interval < stop)
        {
            Simulator::Schedule(interval, sendBroadcast);
        }
    };
    sionna.Start();
    if (broadcastCsi)
    {
        broadcastSocket = Socket::CreateSocket(ap.Get(0), UdpSocketFactory::GetTypeId());
        broadcastSocket->BindToNetDevice(apDevice.Get(0));
        broadcastSocket->SetAllowBroadcast(true);
        NS_ABORT_MSG_IF(broadcastSocket->Connect(InetSocketAddress(Ipv4Address("10.1.1.255"), port)) != 0,
                        "Could not connect the UDP broadcast socket");
        Simulator::Schedule(Seconds(TrafficStart), sendBroadcast);
    }
    if (periodicCsi)
    {
        Simulator::ScheduleNow(captureCsi);
    }
    Simulator::Stop(stop);
    Simulator::Run();
    if (broadcastCsi)
    {
        broadcast.txLog.close();
        NS_ABORT_MSG_IF(!broadcast.txLog, "Could not finish broadcast PPDU log");
        std::cout << "Broadcast UDP: " << broadcastOffered << " offered, " << broadcast.transmitted.size()
                  << " PPDUs transmitted\n";
    }
    if (periodicCsi)
    {
        const auto expectedEpochs = (stop.GetNanoSeconds() - 1) / interval.GetNanoSeconds() + 1;
        NS_ABORT_MSG_IF(capturedEpochs != static_cast<uint64_t>(expectedEpochs),
                        "Periodic CSI missed an epoch");
        std::cout << "Periodic CSI: " << capturedEpochs << " epochs per STA at 1 ms\n";
    }
    std::cout << "station,udp_tx_packets,udp_rx_packets,csi_samples,mean_goodput_mbps,snr_p05_db,snr_min_db\n";
    for (uint32_t i = 0; i < StaCount; ++i)
    {
        const auto bytes = StaticCast<PacketSink>(sinks.Get(i))->GetTotalRx();
        const auto sent = broadcastCsi ? broadcastOffered : (udpTraffic ? sources[i]->GetTotalTx() / packetSize : 0);
        const double goodput = (udpTraffic || broadcastCsi) ? bytes * 8.0 / ((duration - TrafficStart) * 1e6) : 0;
        std::cout << i + 1 << ',' << sent << ','
                  << traces[i].received << ',' << traces[i].samples << ','
                  << goodput;
        auto& snr = traces[i].referenceSnrDb;
        if (snr.empty())
        {
            std::cout << ",,\n";
        }
        else
        {
            std::sort(snr.begin(), snr.end());
            std::cout << ',' << snr[(snr.size() - 1) / 20] << ',' << snr.front() << '\n';
        }
        traces[i].csi.close();
        NS_ABORT_MSG_IF(!traces[i].csi, "Could not finish CSI output for STA " << i + 1);
        if (periodicCsi)
        {
            periodicTraces[i].close();
            NS_ABORT_MSG_IF(!periodicTraces[i], "Could not finish periodic CSI output for STA " << i + 1);
        }
    }
    sionna.Destroy();
    Simulator::Destroy();
}
