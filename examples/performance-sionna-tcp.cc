/*
* Copyright (c) 2024 Yannik Pilz, Zubow, Jan
*
* SPDX-License-Identifier: GPL-2.0-only
*
* Author: Yannik Pilz <y.pilz@campus.tu-berlin.de>
*/

#include <cmath>
#include <limits>
#include <map>
#include <ostream>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "ns3/sionna-helper.h"
#include "ns3/sionna-mobility-model.h"

#include "ns3/sionna-propagation-cache.h"
#include "ns3/sionna-propagation-delay-model.h"
#include "ns3/sionna-propagation-loss-model.h"
#include "ns3/sionna-spectrum-propagation-loss-model.h"
#include "ns3/cfr-tag.h"
#include "ns3/spectrum-module.h"
#include "ns3/spectrum-wifi-helper.h"

#include "ns3/packet-sink-helper.h"
#include "ns3/packet-sink.h"
#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/ssid.h"

#include "ns3/wifi-mac-header.h"
#include "ns3/wifi-mac.h"
#include "ns3/wifi-net-device.h"
#include "ns3/wifi-phy.h"
#include "ns3/wifi-tx-vector.h"
#include "ns3/tcp-westwood-plus.h"
#include "ns3/minstrel-wifi-manager.h"

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("PerformanceSionnaTCP");

std::vector<Ptr<PacketSink>> g_sinks;
uint64_t lastTotalRx10 = 0;
uint64_t lastTotalRx100 = 0;

// std::ofstream ofs_tp("throughput_results.csv"); // This name is also used for pathloss
std::ofstream ofs_throughput("throughput_results.csv");
std::ofstream ofs_snr;      // --snr
std::ofstream ofs_position; // --positions
std::ofstream ofs_minstrel_rates;        // --minstrelRateTrace
std::ofstream ofs_minstrel_rate_changes; // --minstrelRateTrace

// ── SNR constants (match the Munich script; --txPower overrides TX_POWER_DBM) ──
double TX_POWER_DBM = 30.0;                          // default PHY TX power, dBm
static constexpr double NOISE_FIGURE_DB  = 7.0;      // typical WiFi noise figure
// Thermal noise floor for 80 MHz channel with the given noise figure
static const double NOISE_FLOOR_DBM =
    -174.0 + 10.0 * std::log10(80e6) + NOISE_FIGURE_DB; // Around -95dB

std::set<uint32_t> g_staNodeIds;
std::map<std::string, uint32_t> g_macNodeIds;
static constexpr uint32_t INVALID_NODE_ID = 0xFFFFFFFF;

struct PhyRxBeginSample
{
    double timeSeconds;
    Vector pos;
    bool isDataFrame;
    uint32_t packetSize;
    bool hasCfrTag;
    double pathLossDb;
    double rxPowerDbm;
};

std::map<std::pair<uint32_t, uint64_t>, PhyRxBeginSample> g_phyRxBeginSamples;
std::set<std::pair<uint32_t, uint64_t>> g_phyRxFinalized;

std::pair<uint32_t, uint64_t>
MakePhyRxSampleKey(uint32_t nodeId, uint64_t packetUid)
{
    return {nodeId, packetUid};
}

bool
IsStaNode(uint32_t nodeId)
{
    return g_staNodeIds.find(nodeId) != g_staNodeIds.end();
}

Vector
GetNodePosition(uint32_t nodeId)
{
    Ptr<Node> node = NodeList::GetNode(nodeId);
    Ptr<MobilityModel> mob = node ? node->GetObject<MobilityModel>() : nullptr;
    return mob ? mob->GetPosition() : Vector(0, 0, 0);
}

bool
IsWifiDataFrame(Ptr<const Packet> packet)
{
    WifiMacHeader hdr;
    return packet && packet->PeekHeader(hdr) > 0 && hdr.IsData();
}

double
LinearSnrToDb(double snrLinear)
{
    return snrLinear > 0.0 ? 10.0 * std::log10(snrLinear)
                           : std::numeric_limits<double>::quiet_NaN();
}

double
FallbackSnrFromPathLoss(const PhyRxBeginSample& sample)
{
    return sample.hasCfrTag && std::isfinite(sample.rxPowerDbm)
               ? sample.rxPowerDbm - NOISE_FLOOR_DBM
               : std::numeric_limits<double>::quiet_NaN();
}

void
WriteStaPhyLogs(uint32_t rxNodeId,
                uint64_t packetUid,
                const PhyRxBeginSample* beginSample,
                Ptr<const Packet> packet,
                const std::string& rxStatus,
                double phySnrDb,
                const std::string& failureReason = "")
{
    if (!packet)
    {
        return;
    }

    PhyRxBeginSample fallback{};
    if (beginSample == nullptr)
    {
        fallback.timeSeconds = Simulator::Now().GetSeconds();
        fallback.pos = GetNodePosition(rxNodeId);
        fallback.isDataFrame = IsWifiDataFrame(packet);
        fallback.packetSize = packet->GetSize();

        CFRTag tag;
        fallback.hasCfrTag = packet->PeekPacketTag(tag);
        if (fallback.hasCfrTag)
        {
            fallback.pathLossDb = tag.GetPathloss();
            fallback.rxPowerDbm = TX_POWER_DBM - fallback.pathLossDb;
        }
        else
        {
            fallback.pathLossDb = std::numeric_limits<double>::quiet_NaN();
            fallback.rxPowerDbm = std::numeric_limits<double>::quiet_NaN();
        }

        beginSample = &fallback;
    }

    if (!beginSample->isDataFrame)
    {
        return;
    }

    // RxOk/RxError can provide a PHY SNR. RxDrop cannot, so for dropped frames
    // use the same pathloss-based estimate as the L3 logger whenever CFRTag is
    // still present. This avoids losing the "bad" reception samples as NaN.
    double snrDb = std::isfinite(phySnrDb) ? phySnrDb : FallbackSnrFromPathLoss(*beginSample);

    if (ofs_snr.is_open())
    {
        ofs_snr << beginSample->timeSeconds
                << "," << rxNodeId
                << "," << beginSample->pos.x << "," << beginSample->pos.y << "," << beginSample->pos.z
                << "," << beginSample->pathLossDb
                << "," << beginSample->rxPowerDbm
                << "," << snrDb
                << "," << rxStatus
                << "," << packetUid
                << "," << beginSample->packetSize
                << "," << failureReason
                << "\n";
    }

    if (ofs_position.is_open())
    {
        ofs_position << beginSample->timeSeconds
                     << "," << rxNodeId
                     << "," << beginSample->pos.x << "," << beginSample->pos.y << "," << beginSample->pos.z
                     << "," << rxStatus
                     << "," << packetUid
                     << "," << beginSample->packetSize
                     << "," << failureReason
                     << "\n";
    }
}


void
RegisterStaNodes(const NodeContainer& wifiStaNodes)
{
    g_staNodeIds.clear();

    for (uint32_t i = 0; i < wifiStaNodes.GetN(); ++i)
    {
        g_staNodeIds.insert(wifiStaNodes.Get(i)->GetId());
    }
}

uint64_t
GetTotalRxBytes()
{
    uint64_t totalRx = 0;
    for (const auto& sink : g_sinks)
    {
        if (sink)
        {
            totalRx += sink->GetTotalRx();
        }
    }
    return totalRx;
}

uint32_t
ExtractNodeIdFromContext(const std::string& context)
{
    static const std::string needle = "/NodeList/";
    const size_t start = context.find(needle);
    if (start == std::string::npos)
    {
        return INVALID_NODE_ID;
    }

    const size_t idBegin = start + needle.size();
    const size_t idEnd = context.find('/', idBegin);
    if (idEnd == std::string::npos || idEnd == idBegin)
    {
        return INVALID_NODE_ID;
    }

    try
    {
        return static_cast<uint32_t>(std::stoul(context.substr(idBegin, idEnd - idBegin)));
    }
    catch (const std::exception&)
    {
        return INVALID_NODE_ID;
    }
}

uint32_t
ExtractDeviceIdFromContext(const std::string& context)
{
    static const std::string needle = "/DeviceList/";
    const size_t start = context.find(needle);
    if (start == std::string::npos)
    {
        return INVALID_NODE_ID;
    }

    const size_t idBegin = start + needle.size();
    const size_t idEnd = context.find('/', idBegin);
    if (idEnd == std::string::npos || idEnd == idBegin)
    {
        return INVALID_NODE_ID;
    }

    try
    {
        return static_cast<uint32_t>(std::stoul(context.substr(idBegin, idEnd - idBegin)));
    }
    catch (const std::exception&)
    {
        return INVALID_NODE_ID;
    }
}

std::string
MacAddressToString(Mac48Address address)
{
    std::ostringstream stream;
    stream << address;
    return stream.str();
}

uint32_t
LookupNodeIdForMac(Mac48Address address)
{
    const auto it = g_macNodeIds.find(MacAddressToString(address));
    return it != g_macNodeIds.end() ? it->second : INVALID_NODE_ID;
}

void
RegisterWifiDeviceMacs(const NetDeviceContainer& devices)
{
    for (uint32_t i = 0; i < devices.GetN(); ++i)
    {
        Ptr<WifiNetDevice> wifiDevice = DynamicCast<WifiNetDevice>(devices.Get(i));
        if (!wifiDevice || !wifiDevice->GetMac() || !wifiDevice->GetNode())
        {
            continue;
        }

        g_macNodeIds[MacAddressToString(wifiDevice->GetMac()->GetAddress())] =
            wifiDevice->GetNode()->GetId();
    }
}

std::string
WifiModeToString(WifiMode mode)
{
    return mode.GetUniqueName();
}

void
MinstrelRateChangeTrace(std::string context, uint64_t oldRate, uint64_t newRate)
{
    if (!ofs_minstrel_rate_changes.is_open())
    {
        return;
    }

    const uint32_t nodeId = ExtractNodeIdFromContext(context);
    const uint32_t deviceId = ExtractDeviceIdFromContext(context);

    ofs_minstrel_rate_changes << Simulator::Now().GetSeconds()
                              << "," << nodeId
                              << "," << deviceId
                              << "," << oldRate
                              << "," << newRate
                              << "," << (newRate / 1e6)
                              << "\n";
}

void
MinstrelTxVectorTrace(std::string context,
                      Ptr<const Packet> packet,
                      uint16_t channelFreqMhz,
                      WifiTxVector txVector,
                      MpduInfo mpduInfo,
                      uint16_t staId)
{
    if (!ofs_minstrel_rates.is_open() || !packet)
    {
        return;
    }

    WifiMacHeader hdr;
    if (packet->PeekHeader(hdr) == 0 || !hdr.IsData())
    {
        return;
    }

    const uint32_t txNodeId = ExtractNodeIdFromContext(context);
    const uint32_t txDeviceId = ExtractDeviceIdFromContext(context);
    const Mac48Address dstAddress = hdr.GetAddr1();
    const Mac48Address srcAddress = hdr.GetAddr2();
    const uint32_t srcNodeId = LookupNodeIdForMac(srcAddress);
    const uint32_t dstNodeId = LookupNodeIdForMac(dstAddress);
    const uint16_t channelWidthMhz = txVector.GetChannelWidth();
    const uint16_t guardIntervalNs = txVector.GetGuardInterval();
    const uint8_t nss = txVector.GetNss();
    const uint64_t rateBps = txVector.GetMode().GetDataRate(txVector);

    ofs_minstrel_rates << Simulator::Now().GetSeconds()
                       << "," << txNodeId
                       << "," << txDeviceId
                       << "," << srcNodeId
                       << "," << dstNodeId
                       << "," << MacAddressToString(dstAddress)
                       << "," << MacAddressToString(srcAddress)
                       << "," << packet->GetUid()
                       << "," << WifiModeToString(txVector.GetMode())
                       << "," << rateBps
                       << "," << (rateBps / 1e6)
                       << "," << channelFreqMhz
                       << "," << channelWidthMhz
                       << "," << guardIntervalNs
                       << "," << static_cast<uint32_t>(nss)
                       << "," << txVector.IsAggregation()
                       << "," << static_cast<uint32_t>(mpduInfo.type)
                       << "," << mpduInfo.mpduRefNumber
                       << "," << staId
                       << "\n";
}

/**
 * PHY-level reception logging.
 *
 * We latch the receiver position at PhyRxBegin (start of reception) and write
 * the final CSV row only once the reception outcome is known. This keeps the
 * CSV structure close to the original while also capturing failed receptions
 * that never make it to IPv4/TCP.
 */
void
PhyRxBeginTrace(std::string context,
                Ptr<const Packet> packet,
                std::map<WifiSpectrumBandInfo, double> rxPowerWPerBand)
{
    (void) rxPowerWPerBand;

    const uint32_t rxNodeId = ExtractNodeIdFromContext(context);
    if (rxNodeId == INVALID_NODE_ID || !IsStaNode(rxNodeId) || !packet)
    {
        return;
    }

    PhyRxBeginSample sample{};
    sample.timeSeconds = Simulator::Now().GetSeconds();
    sample.pos = GetNodePosition(rxNodeId);
    sample.isDataFrame = IsWifiDataFrame(packet);
    sample.packetSize = packet->GetSize();

    CFRTag tag;
    sample.hasCfrTag = packet->PeekPacketTag(tag);
    if (sample.hasCfrTag)
    {
        sample.pathLossDb = tag.GetPathloss();
        sample.rxPowerDbm = TX_POWER_DBM - sample.pathLossDb;
    }
    else
    {
        sample.pathLossDb = std::numeric_limits<double>::quiet_NaN();
        sample.rxPowerDbm = std::numeric_limits<double>::quiet_NaN();
    }

    g_phyRxBeginSamples[MakePhyRxSampleKey(rxNodeId, packet->GetUid())] = sample;
}

void
PhyRxOkTrace(std::string context,
             Ptr<const Packet> packet,
             double snrLinear,
             WifiMode mode,
             WifiPreamble preamble)
{
    (void) mode;
    (void) preamble;

    const uint32_t rxNodeId = ExtractNodeIdFromContext(context);
    if (rxNodeId == INVALID_NODE_ID || !IsStaNode(rxNodeId) || !packet)
    {
        return;
    }

    const auto key = MakePhyRxSampleKey(rxNodeId, packet->GetUid());
    if (g_phyRxFinalized.find(key) != g_phyRxFinalized.end())
    {
        return;
    }
    auto it = g_phyRxBeginSamples.find(key);

    WriteStaPhyLogs(rxNodeId,
                    packet->GetUid(),
                    it != g_phyRxBeginSamples.end() ? &it->second : nullptr,
                    packet,
                    "OK",
                    LinearSnrToDb(snrLinear));

    g_phyRxFinalized.insert(key);

    if (it != g_phyRxBeginSamples.end())
    {
        g_phyRxBeginSamples.erase(it);
    }
}

void
PhyRxErrorTrace(std::string context, Ptr<const Packet> packet, double snrLinear)
{
    const uint32_t rxNodeId = ExtractNodeIdFromContext(context);
    if (rxNodeId == INVALID_NODE_ID || !IsStaNode(rxNodeId) || !packet)
    {
        return;
    }

    const auto key = MakePhyRxSampleKey(rxNodeId, packet->GetUid());
    if (g_phyRxFinalized.find(key) != g_phyRxFinalized.end())
    {
        return;
    }
    auto it = g_phyRxBeginSamples.find(key);

    WriteStaPhyLogs(rxNodeId,
                    packet->GetUid(),
                    it != g_phyRxBeginSamples.end() ? &it->second : nullptr,
                    packet,
                    "ERROR",
                    LinearSnrToDb(snrLinear));

    g_phyRxFinalized.insert(key);

    if (it != g_phyRxBeginSamples.end())
    {
        g_phyRxBeginSamples.erase(it);
    }
}

void
PhyRxDropTrace(std::string context, Ptr<const Packet> packet, WifiPhyRxfailureReason reason)
{
    const uint32_t rxNodeId = ExtractNodeIdFromContext(context);
    if (rxNodeId == INVALID_NODE_ID || !IsStaNode(rxNodeId) || !packet)
    {
        return;
    }

    const auto key = MakePhyRxSampleKey(rxNodeId, packet->GetUid());
    if (g_phyRxFinalized.find(key) != g_phyRxFinalized.end())
    {
        return;
    }
    auto it = g_phyRxBeginSamples.find(key);

    WriteStaPhyLogs(rxNodeId,
                    packet->GetUid(),
                    it != g_phyRxBeginSamples.end() ? &it->second : nullptr,
                    packet,
                    "DROP",
                    std::numeric_limits<double>::quiet_NaN(),
                    std::to_string(static_cast<int>(reason)));

    g_phyRxFinalized.insert(key);

    if (it != g_phyRxBeginSamples.end())
    {
        g_phyRxBeginSamples.erase(it);
    }
}

/**
 * Calculate the throughput
 */
void
CalculateThroughput10()
{
    Time now = Simulator::Now(); /* Return the simulator's virtual time. */
    const uint64_t totalRx = GetTotalRxBytes();
    double cur = (totalRx - lastTotalRx10) * 8.0 /
                 1e4; /* Convert Application RX Packets to MBits. */
    // std::cout << now.GetSeconds() << "s: \t" << cur << " Mbit/s" << std::endl;
    lastTotalRx10 = totalRx;

    ofs_throughput << now.GetSeconds() << "," << cur << ",10\n";

    Simulator::Schedule(MilliSeconds(10), &CalculateThroughput10);
}

void
CalculateThroughput100()
{
    Time now = Simulator::Now(); /* Return the simulator's virtual time. */
    const uint64_t totalRx = GetTotalRxBytes();
    double cur = (totalRx - lastTotalRx100) * 8.0 /
                 1e5; /* Convert Application RX Packets to MBits. */
    std::cout << now.GetSeconds() << "s: \t" << cur << " Mbit/s" << std::endl;
    lastTotalRx100 = totalRx;

    ofs_throughput << now.GetSeconds() << "," << cur << ",100\n";

    Simulator::Schedule(MilliSeconds(100), &CalculateThroughput100);
}

double
RunSimulation(  const std::string environment,
                const uint32_t numStas,
                const bool mobile_scenario,
                const double mobile_speed,
                const bool caching,
                const int mode,
                const int sub_mode,
                const bool verbose,
                const int fixed_coherence_time_ms,
                const int data_Rate_mbps,
                const std::string& rate_adaptation,
                const uint32_t mcs,
                const int seed,
                const bool enable_snr,
                const bool enable_positions,
                const bool enable_minstrel_rate_trace)
{
    g_sinks.clear();
    g_phyRxBeginSamples.clear();
    g_phyRxFinalized.clear();
    g_macNodeIds.clear();
    lastTotalRx10 = 0;
    lastTotalRx100 = 0;

    // Wifi config
    int wifi_channel_num = 42; // center at 5200, set to 40 or 42
    int channel_width = 80; //set to 20 or 80
    // Use a single seed value so ns-3 and the Python server share the same run seed.
    RngSeedManager::SetSeed(seed);

    SionnaHelper sionnaHelper(environment, "tcp://localhost:5555");

    // Create Station and Access Points, one access point and variable Stations
    NodeContainer wifiStaNodes;
    wifiStaNodes.Create(numStas);

    NodeContainer wifiApNode;
    wifiApNode.Create(1);

    // What does this do?
    Config::Set("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phy/ChannelWidth",
                UintegerValue(channel_width));

    Ptr<SionnaPropagationCache> propagationCache =
        CreateObject<SionnaPropagationCache>();
    propagationCache->SetSionnaHelper(sionnaHelper);
    propagationCache->SetCaching(caching);

    Ptr<MultiModelSpectrumChannel> spectrumChannel =
        CreateObject<MultiModelSpectrumChannel>();

    Ptr<SionnaPropagationLossModel> lossModel =
        CreateObject<SionnaPropagationLossModel>();
    lossModel->SetPropagationCache(propagationCache);
    spectrumChannel->AddPropagationLossModel(lossModel);

    // SISO only
    Ptr<SionnaSpectrumPropagationLossModel> spectrumLossModel =
        CreateObject<SionnaSpectrumPropagationLossModel>();
    spectrumLossModel->SetPropagationCache(propagationCache);
    spectrumChannel->AddSpectrumPropagationLossModel(spectrumLossModel);

    Ptr<SionnaPropagationDelayModel> delayModel =
        CreateObject<SionnaPropagationDelayModel>();
    delayModel->SetPropagationCache(propagationCache);
    spectrumChannel->SetPropagationDelayModel(delayModel);

    constexpr double receiverNoiseFigureDb = 7.0;
    spectrumLossModel->SetReceiverNoiseFigureDb(receiverNoiseFigureDb);
    SpectrumWifiPhyHelper spectrumPhy;
    spectrumPhy.Set("RxNoiseFigure", DoubleValue(receiverNoiseFigureDb));
    spectrumPhy.SetChannel(spectrumChannel);
    spectrumPhy.SetErrorRateModel("ns3::NistErrorRateModel");
    spectrumPhy.Set("TxPowerStart", DoubleValue(TX_POWER_DBM));
    spectrumPhy.Set("TxPowerEnd",   DoubleValue(TX_POWER_DBM));

    // Wifi and MAC
    WifiMacHelper mac;
    Ssid ssid = Ssid("ns-3-ssid");

    WifiHelper wifi;
    WifiStandard wifi_standard = WIFI_STANDARD_80211ax;
    wifi.SetStandard(wifi_standard);

    std::string channelStr = "{" + std::to_string(wifi_channel_num) + ", " +
                             std::to_string(channel_width) + ", BAND_5GHZ, 0}";
    spectrumPhy.Set("ChannelSettings", StringValue(channelStr));

    const std::string wifiManager = rate_adaptation == "fixed" ? "ConstantRate" : "MinstrelHt";
    uint32_t rtsThreshold = 999999; // disabled even for large A-MPDU
    if (rate_adaptation == "fixed")
    {
        wifi.SetRemoteStationManager("ns3::" + wifiManager + "WifiManager",
                                     "DataMode",
                                     StringValue("HeMcs" + std::to_string(mcs)),
                                     "ControlMode",
                                     StringValue("OfdmRate24Mbps"),
                                     "RtsCtsThreshold",
                                     UintegerValue(rtsThreshold));
    }
    else
    {
        wifi.SetRemoteStationManager("ns3::" + wifiManager + "WifiManager",
                                     "RtsCtsThreshold",
                                     UintegerValue(rtsThreshold));
    }

    // TCP Setup
    DataRate dataRate(std::to_string(data_Rate_mbps) + "Mb/s");
    std::string tcpVariant{"ns3::TcpCubic"};

    Config::SetDefault("ns3::TcpL4Protocol::SocketType",
        TypeIdValue(TypeId::LookupByName(tcpVariant)));
    Config::SetDefault("ns3::TcpSocket::SegmentSize", UintegerValue(1472));

    NetDeviceContainer staDevices;
    mac.SetType("ns3::StaWifiMac",
                "Ssid",        SsidValue(ssid),
                "ActiveProbing", BooleanValue(true));
    spectrumPhy.Set("ChannelSettings", StringValue(channelStr));
    staDevices = wifi.Install(spectrumPhy, mac, wifiStaNodes);

    NetDeviceContainer apDevices;
    mac.SetType("ns3::ApWifiMac",
                "Ssid",              SsidValue(ssid),
                "BeaconGeneration",  BooleanValue(true),
                "BeaconInterval",    TimeValue(MicroSeconds(102400)),
                "EnableBeaconJitter", BooleanValue(false));
    spectrumPhy.Set("ChannelSettings", StringValue(channelStr));
    apDevices = wifi.Install(spectrumPhy, mac, wifiApNode);

    if (enable_minstrel_rate_trace)
    {
        RegisterWifiDeviceMacs(staDevices);
        RegisterWifiDeviceMacs(apDevices);
    }

    MobilityHelper mobility;

    if (mobile_scenario)
    {
        // static AP
        mobility.SetMobilityModel("ns3::SionnaMobilityModel");
        mobility.Install(wifiApNode);
        // mobile STA
        mobility.SetMobilityModel("ns3::SionnaMobilityModel",
                                  "Model",
                                  EnumValue(SionnaMobilityModel::MODEL_RANDOM_WALK),
                                  "Speed",
                                  StringValue("ns3::ConstantRandomVariable[Constant=" +
                                              std::to_string(mobile_speed) + "]"),
                                  "Wall",
                                  BooleanValue(true));
        mobility.Install(wifiStaNodes);
    }
    else
    {
        // all nodes are static
        mobility.SetMobilityModel("ns3::SionnaMobilityModel");
        mobility.Install(wifiStaNodes);
        mobility.Install(wifiApNode);
    }

    // Independent random stream for mobility
    int64_t stream = 1000000;

    // Assign streams
    int64_t used = 0;
    used = mobility.AssignStreams(wifiApNode, stream);
    stream += used;

    used = mobility.AssignStreams(wifiStaNodes, stream);
    stream += used;

    Ptr<UniformRandomVariable> randX = CreateObject<UniformRandomVariable>();
    Ptr<UniformRandomVariable> randY = CreateObject<UniformRandomVariable>();
    randX->SetStream(stream++);
    randY->SetStream(stream++);
    randX->SetAttribute("Min", DoubleValue(0.1));
    randX->SetAttribute("Max", DoubleValue(5.9));
    randY->SetAttribute("Min", DoubleValue(0.1));
    randY->SetAttribute("Max", DoubleValue(3.9));

    // For Apartment Setting
    if ((environment == "apartment/apartment.xml") || (environment == "apartment_wood/apartment_wood.xml"))
    {
        std::cout << "Apartment executed" << std::endl;

        wifiApNode.Get(0)->GetObject<MobilityModel>()->SetPosition(Vector(-1,0.5,1.5));

        // Create a random variable to choose the zone and generate coordinates
        Ptr<UniformRandomVariable> randVar = CreateObject<UniformRandomVariable>();
        randVar->SetStream(stream++);

        for (uint32_t i = 0; i < numStas; i++)
        {
            // Randomly choose a zone: 0, 1, or 2
            int zone = static_cast<int>(randVar->GetValue(0, 3));
            double posX, posY, posZ;

            // Keep the newer L3 script behavior: restrict apartment STAs to
            // the AP room unless this line is removed for all-zone placement.
            zone = 0;

            if (zone == 0)
            {
                // Same room as AP
                posX = randVar->GetValue(-2.9, -0.7);
                posY = randVar->GetValue(0.5, 3.0);
                posZ = 1.6;
            }
            else if (zone == 1)
            {
                // Room with door to AP
                posX = randVar->GetValue(-5.0, -4.0);
                posY = 3.0;
                posZ = 1.6;
            }
            else
            {
                // Room next to AP, no direct door
                posX = -4.5;
                posY = randVar->GetValue(0.6, 2.0);
                posZ = 1.6;
            }

            wifiStaNodes.Get(i)->GetObject<MobilityModel>()->SetPosition(
                Vector(posX, posY, posZ));
        }
    }
    else if (environment == "munich/munich.xml")
    {
        std::cout << "Munich executed" << std::endl;

        wifiApNode.Get(0)->GetObject<MobilityModel>()->SetPosition(Vector(8.5, 21.0, 27.0));

        for (uint32_t i = 0; i < numStas; i++)
        {
            wifiStaNodes.Get(i)->GetObject<MobilityModel>()->SetPosition(
                Vector(45.0, 90.0, 1.5));
        }
    }
    else
    {
        wifiApNode.Get(0)->GetObject<MobilityModel>()->SetPosition(Vector(1.0, 2.0, 1.0));
        for (uint32_t i = 0; i < numStas; i++)
        {
            wifiStaNodes.Get(i)->GetObject<MobilityModel>()->SetPosition(
                Vector(randX->GetValue(), randY->GetValue(), 1.0));
        }
    }

    // configure IP
    InternetStackHelper stack;
    stack.Install(wifiApNode);
    stack.Install(wifiStaNodes);

    Ipv4AddressHelper address;
    address.SetBase("10.1.1.0", "255.255.255.0");
    Ipv4InterfaceContainer wifiStaInterfaces = address.Assign(staDevices);
    address.Assign(apDevices);

    Ipv4GlobalRoutingHelper::PopulateRoutingTables();

    /* Install TCP receivers on all STAs */
    PacketSinkHelper sinkHelper("ns3::TcpSocketFactory",
        InetSocketAddress(Ipv4Address::GetAny(), 9));
    ApplicationContainer clientApps;
    for (uint32_t i = 0; i < numStas; ++i)
    {
        ApplicationContainer staSinkApps = sinkHelper.Install(wifiStaNodes.Get(i));
        clientApps.Add(staSinkApps);
        g_sinks.push_back(StaticCast<PacketSink>(staSinkApps.Get(0)));
    }

    /* Install one downstream TCP transmitter on the AP per STA */
    ApplicationContainer serverApps;
    for (uint32_t i = 0; i < numStas; ++i)
    {
        OnOffHelper server("ns3::TcpSocketFactory",
                           InetSocketAddress(wifiStaInterfaces.GetAddress(i), 9));
        server.SetAttribute("PacketSize", UintegerValue(1472));
        server.SetAttribute("OnTime", StringValue("ns3::ConstantRandomVariable[Constant=1]"));
        server.SetAttribute("OffTime", StringValue("ns3::ConstantRandomVariable[Constant=0]"));
        server.SetAttribute("DataRate", DataRateValue(DataRate(dataRate)));
        serverApps.Add(server.Install(wifiApNode.Get(0)));
    }

    // Start applications.
    clientApps.Start(Seconds(0.9));
    clientApps.Stop(Seconds(10.0));

    serverApps.Start(Seconds(1.0));
    serverApps.Stop(Seconds(10.0));
    Simulator::Schedule(Seconds(1.01), &CalculateThroughput10);
    Simulator::Schedule(Seconds(1.1), &CalculateThroughput100);

    // set center frequency for Sionna
    double fc = get_center_freq(apDevices.Get(0));
    sionnaHelper.Configure(fc,
                           channel_width,
                           getFFTSize(wifi_standard, channel_width),
                           getSubcarrierSpacing(wifi_standard),
                           fixed_coherence_time_ms);
    sionnaHelper.SetMode(mode);
    sionnaHelper.SetSubMode(sub_mode);

    Simulator::Stop(Seconds(10.0));

    // PHY-level SNR and position logging.
    // We sample position at PhyRxBegin and emit the CSV row on RxOk/RxError/RxDrop,
    // so failed decodes are logged too and the sampled position no longer depends
    // on whether the packet made it up to IPv4/TCP.
    if (enable_snr || enable_positions)
    {
        RegisterStaNodes(wifiStaNodes);

        if (enable_snr)
            ofs_snr << "Time_s,STA_NodeId,pos_x,pos_y,pos_z,PathLoss_dB,RxPower_dBm,SNR_dB,RxStatus,PacketUid,PacketSize_Bytes,FailureReason\n";

        if (enable_positions)
            ofs_position << "Time_s,STA_NodeId,pos_x,pos_y,pos_z,RxStatus,PacketUid,PacketSize_Bytes,FailureReason\n";

        Config::Connect("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phy/$ns3::WifiPhy/PhyRxBegin",
                        MakeCallback(&PhyRxBeginTrace));
        Config::Connect("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phy/$ns3::WifiPhy/PhyRxDrop",
                        MakeCallback(&PhyRxDropTrace));
        Config::Connect("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phy/$ns3::WifiPhy/State/RxError",
                        MakeCallback(&PhyRxErrorTrace));
        Config::Connect("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phy/$ns3::WifiPhy/State/RxOk",
                        MakeCallback(&PhyRxOkTrace));
    }

    if (enable_minstrel_rate_trace)
    {
        ofs_minstrel_rates << "Time_s,TxNodeId,TxDeviceId,SrcNodeId,DstNodeId,DstMac,SrcMac,PacketUid,Mode,Rate_bps,Rate_Mbps,ChannelFreq_MHz,ChannelWidth_MHz,GuardInterval_ns,Nss,IsAggregated,MpduType,MpduRefNumber,StaId\n";
        ofs_minstrel_rate_changes << "Time_s,NodeId,DeviceId,OldRate_bps,NewRate_bps,NewRate_Mbps\n";

        Config::Connect("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phy/$ns3::WifiPhy/MonitorSnifferTx",
                        MakeCallback(&MinstrelTxVectorTrace));
        Config::Connect("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/RemoteStationManager/$ns3::MinstrelHtWifiManager/Rate",
                        MakeCallback(&MinstrelRateChangeTrace));
    }

    // Log for throughput:
    ofs_throughput << "Time,Throughput_Mbps,measuring interval in ms\n";

    auto startTime = std::chrono::system_clock::now();

    sionnaHelper.Start();
    Simulator::Run();
    Simulator::Destroy();

    // propagationCache->PrintStats();

    sionnaHelper.Destroy();

    ofs_throughput.close();
    if (enable_snr)
        ofs_snr.close();
    if (enable_positions)
        ofs_position.close();
    if (enable_minstrel_rate_trace)
    {
        ofs_minstrel_rates.close();
        ofs_minstrel_rate_changes.close();
    }

    auto endTime = std::chrono::system_clock::now();
    std::chrono::duration<double> elapsedTime = endTime - startTime;
    double computationTime = elapsedTime.count();

    std::ofstream ofs_compTime("computationtime.csv", std::ios::app);

    ofs_compTime << fixed_coherence_time_ms << "," << computationTime << "," << mobile_speed << "," << seed << "\n";
    ofs_compTime.close();

    std::cout << "Finished simulation with " << numStas << " stations in "
              << computationTime << " sec" << std::endl << std::endl;

    return computationTime;
}

int
main(int argc, char* argv[])
{
   bool verbose = false;
   bool caching = false;
   //std::string environment = "simple_room/simple_room.xml";
   std::string environment = "apartment/apartment.xml";
   int wifi_channel_num = 40;
   bool mobile_scenario = false;
   double mobile_speed = 1.0;
   int sim_min_stas = 1;
   int sim_max_stas = 4;
   int mode = 3;
   int sub_mode = 16;
   int fixed_coherence_time_ms = 0;
   int data_Rate_mbps = 150;
   std::string rate_adaptation = "minstrel";
   uint32_t mcs = 11;
   int seed = 1;
   bool enable_snr = false;
   bool enable_positions = false;
   bool enable_minstrel_rate_trace = false;

   CommandLine cmd(__FILE__);
   cmd.AddValue("channel", "The WiFi channel number", wifi_channel_num);
   cmd.AddValue("mobile_scenario", "Enable node movement", mobile_scenario);
   cmd.AddValue("mobile_speed", "STA speed when mobile_scenario is true", mobile_speed);
   cmd.AddValue("sim_min_stas", "Min number of STAs to be simulated", sim_min_stas);
   cmd.AddValue("sim_max_stas", "Max number of STAs to be simulated", sim_max_stas);
   cmd.AddValue("environment", "Xml file of Sionna environment", environment);
   cmd.AddValue("caching", "Enable caching of propagation delay and loss; disabled by default", caching);
   cmd.AddValue("mode", "The Sionna mode", mode);
   cmd.AddValue("sub_mode", "The Sionna submode", sub_mode);
   cmd.AddValue("verbose", "Enable logging", verbose);
   cmd.AddValue("fixedCoherenceTimeMs", "The fixed coherence time in msec", fixed_coherence_time_ms);
   cmd.AddValue("dataRate", "Data Rate in Mb/s", data_Rate_mbps);
   cmd.AddValue("rateAdaptation", "Rate control: minstrel or fixed", rate_adaptation);
   cmd.AddValue("mcs", "Fixed HE MCS when rateAdaptation=fixed (0--11)", mcs);
   cmd.AddValue("seed", "Set the seed for the run", seed);
   cmd.AddValue("snr", "Enable PHY-level per-reception SNR logging (including failed decodes) to snr_results.csv", enable_snr);
   cmd.AddValue("positions", "Enable PHY-level per-reception position logging to position_results.csv", enable_positions);
   cmd.AddValue("minstrelRateTrace", "Enable Minstrel per-TX-rate and rate-change logging", enable_minstrel_rate_trace);
   cmd.AddValue("txPower", "Transmit power in dBm (used by PHY and SNR math)", TX_POWER_DBM);

   cmd.Parse(argc, argv);

   if (rate_adaptation != "minstrel" && rate_adaptation != "fixed")
   {
       NS_FATAL_ERROR("rateAdaptation must be 'minstrel' or 'fixed'");
   }
   if (rate_adaptation == "fixed" && mcs > 11)
   {
       NS_FATAL_ERROR("fixed HE MCS must be in [0, 11]");
   }

   if (enable_snr)
       ofs_snr.open("snr_results.csv");

   if (enable_positions)
   {
       ofs_position.open("position_results.csv");
       std::cout << "Position logging enabled → position_results.csv" << std::endl;
       std::cout << "  (now sampled at PHY reception start, with OK/ERROR/DROP status columns)" << std::endl;
   }

   if (enable_minstrel_rate_trace)
   {
       ofs_minstrel_rates.open("minstrel_rate_results.csv");
       ofs_minstrel_rate_changes.open("minstrel_rate_changes.csv");
       std::cout << "Minstrel rate tracing enabled -> minstrel_rate_results.csv, minstrel_rate_changes.csv" << std::endl;
   }

   if (verbose)
   {
       LogComponentEnable("SionnaHelper", LOG_LEVEL_DEBUG);
       LogComponentEnable("SionnaPropagationDelayModel", LOG_INFO);
       LogComponentEnable("SionnaPropagationDelayModel", LOG_PREFIX_TIME);
   }

   std::cout << "Performance test: 1 AP and N STAs with ns3sionna" << std::endl;
   std::cout << "Config: ch " << wifi_channel_num << " mob " << mobile_scenario;
   std::cout << " speed " << mobile_speed;
   std::cout << " caching " << caching << " env " << environment;
   std::cout << " mode " << mode << " submode " << sub_mode << std::endl;
   std::cout << " rateAdaptation " << rate_adaptation;
   if (rate_adaptation == "fixed")
       std::cout << " MCS " << mcs;
   std::cout << std::endl;
   std::cout << " txPower " << TX_POWER_DBM << " dBm";
   std::cout << " snr " << enable_snr
             << " positions " << enable_positions
             << " minstrelRateTrace " << enable_minstrel_rate_trace << std::endl;

   uint32_t numStas = sim_min_stas;
   double computationTime = 0.0;
   while (computationTime < 2 * 60 * 60 && numStas <= (uint32_t)sim_max_stas)
   {
       computationTime = RunSimulation(environment, numStas, mobile_scenario,
                                       mobile_speed, caching, mode, sub_mode,
                                       verbose, fixed_coherence_time_ms,
                                       data_Rate_mbps, rate_adaptation, mcs,
                                       seed, enable_snr,
                                       enable_positions,
                                       enable_minstrel_rate_trace);
       numStas = numStas * 2;
   }

   return 0;
}
