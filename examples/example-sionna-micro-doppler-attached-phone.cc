/*
 * Copyright (c) 2026 Zubow
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: zubow@tkn.tu-berlin.de
 */

// Device-free-localization coupling example: a passive walking human (mesh with
// a walk-animation manifest) carries a smartphone.  The phone is a radio node
// (STA) *attached* to the human: it has no independent mobility, the server
// places it at parent_pos + R_z(heading)*offset before every CSI request
// (SionnaHelper::SionnaPassiveAttachment, server _place_attached_nodes).
//
// Roles (reversed vs. the OMP-localization example, where the STA is the TX):
//   - AP  = static transmitter (TX), sounds the channel.
//   - Phone = STA = receiver (RX), co-moving with the human.
// The AP sends one echo packet every --echoIntervalMs (5 ms = 200 pkt/s); the
// phone receives them and dumps the per-packet CFR (CSI) tag, the wideband
// path loss and the phone's ns-3 mobility position into CSV files.  ns-3 does
// not simulate the motion itself: the server computes the co-moving position
// and feeds it back into the ns-3 mobility model with each CSI response
// (SionnaPropagationCache writes it via SetPosition), so the phone's ns-3
// position tracks the server-side trajectory.  That feedback is position-only
// (GetVelocity() stays 0) and tied to channel computations, so the
// authoritative co-moving trajectory (position AND velocity, written per CSI
// request) is the server ground-truth CSV (passive_ground_truth.csv, rows
// keyed by the attached radio-node id).
//
// The offline analysis (examples/example-sionna-micro-doppler-attached-phone.py)
// turns the CFR stream into a micro-Doppler spectrogram of the coupled
// phone+human channel, overlaid with analytic Doppler references derived from
// the server ground truth.
//
// Limitations: SISO only; the classic (position) time-evolution path -- passive
// objects are rejected in LAH mode.
//
//  To run: ./examples/example-sionna-micro-doppler-attached-phone.sh

// Sionna models
#include "ns3/sionna-helper.h"
#include "ns3/sionna-propagation-cache.h"
#include "ns3/sionna-propagation-delay-model.h"
#include "ns3/sionna-propagation-loss-model.h"
#include "ns3/sionna-spectrum-propagation-loss-model.h"
#include "ns3/sionna-mobility-model.h"
#include "ns3/cfr-tag.h"

// Ns-3 modules
#include <ns3/wifi-spectrum-phy-interface.h>
#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/spectrum-wifi-helper.h"
#include "ns3/ssid.h"
#include "ns3/spectrum-module.h"

#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>


using namespace ns3;

NS_LOG_COMPONENT_DEFINE("ExampleSionnaMicroDopplerAttachedPhone");

// The phone (RX) node.  Resolved directly in main() instead of via the RX
// trace's "to" address: the echo socket is bound to INADDR_ANY, so the trace
// reports 0.0.0.0 and can never be mapped back to a node.
Ptr<Node> g_rxNode;

// CSI (one complex value per line; each packet block ends with a 1+0j sentinel)
std::string csiFname = "example-sionna-micro-doppler-attached-phone.csv";
std::ofstream ofs_csi(csiFname);
// Wideband path loss per packet
std::string plFname = "example-sionna-micro-doppler-attached-phone-pathloss.csv";
std::ofstream ofs_pl(plFname);
// Packet sim time + phone (RX) ns-3 mobility position per packet.  The server
// feeds the co-moving position back into the ns-3 mobility model (see header),
// so these position columns track the server trajectory; the analysis uses only
// the timestamps from here and takes the authoritative phone trajectory
// (position AND velocity) from the server ground-truth CSV.
std::string tpFname = "example-sionna-micro-doppler-attached-phone-time-pos.csv";
std::ofstream ofs_tp(tpFname);

/*
 * Trace application layer, here the UdpEchoServer running on the phone (RX).
 * For each received packet the CFR (CSI) is retrieved from the tag and dumped
 * to file, together with the packet sim time and the phone's ns-3 mobility
 * position (fed back from the server; see header).  The receiver of a downlink
 * packet is the phone (resolved via g_rxNode; the trace's "to" address is the
 * socket's INADDR_ANY bind address); its authoritative co-moving trajectory is
 * recorded server-side in the ground truth.
 */
void RxTraceWithAddresses(std::string context, Ptr<const Packet> packet, const Address &from, const Address &to) {

    // The echo server runs on the phone (RX); main() resolved it directly
    // (the trace's "to" address is 0.0.0.0 for the INADDR_ANY-bound socket).
    Ptr<Node> rx_node = g_rxNode;
    Ptr<MobilityModel> mobility = rx_node->GetObject<MobilityModel>();
    Vector pos = mobility->GetPosition();
    NS_LOG_INFO(Simulator::Now().GetSeconds() << "s: Phone (RX) node: " << rx_node->GetId()
        << ": ns-3 Pos: (" << pos.x << "," << pos.y << "," << pos.z << ")");

    NS_LOG_INFO("*** " << Simulator::Now().GetSeconds() << "s [" << context << "]: Phone received packet of " << packet->GetSize() << " bytes"
        << " from: " << InetSocketAddress::ConvertFrom(from).GetIpv4() << " to: " << InetSocketAddress::ConvertFrom(to).GetIpv4());

    // check to see whether packet is tagged with CSI/CFR
    CFRTag tag;
    if (packet->PeekPacketTag(tag))
    {
        // dump CSI
        dumpComplexVecToStream(tag.GetComplexes(), ofs_csi);
        // dump pathloss
        double pathLossDb = tag.GetPathloss();
        ofs_pl << pathLossDb << std::endl;
        // dump packet sim time + phone ns-3 mobility position
        ofs_tp << Simulator::Now().GetSeconds() << "," << pos.x << "," << pos.y << "," << pos.z << std::endl;
    }
}


int
main(int argc, char* argv[])
{
    bool verbose = true;
    bool tracing = true;
    bool caching = true;
    std::string environment = "simple_room/simple_room.xml";
    int wifi_channel_num = 42; // center at 5210
    int sim_end_time_sec = 10;
    int channel_width = 80;
    int fixed_coherence_time_ms = 10;
    int echoIntervalMs = 5;   // 200 pkt/s Stage-2 rate (micro-Doppler needs fast sampling)
    std::string serverAddress = "tcp://localhost:5555";

    // Passive scatterer object (the walking human).  Empty passiveMesh AND
    // passiveAnimManifest disable passive objects (and thus the attachment).
    std::string passiveMesh = "";        // OBJ mesh file, relative to the scene folder
    std::string passiveAnimManifest = "";// walk-animation manifest (JSON); mutually exclusive with passiveMesh
    uint32_t passiveId = 1000001;        // must be >= 1000000 (passive ID range)
    std::string passiveMaterial = "";    // empty -> server default "human_body"
    double passiveSpeed = 1.0;           // constant travel speed [m/s]
    std::string passiveWaypoints = "";   // "x,y,z[:pause];x,y,z[:pause];..." (AABB-center positions)
    bool passiveAlignHeading = true;     // rotate mesh to face travel direction

    // Attachment: the phone (STA/RX) is rigidly co-moving with the human.  The
    // offset is in the passive object's local frame (forward = +x, left = +y,
    // up = +z) relative to the mesh AABB center; with followHeading the offset
    // rotates with the travel heading (body-mounted, e.g. a phone held in the
    // hand).  The server places the phone at parent_pos + R_z(heading)*offset
    // before every CSI request, overriding the node's own mobility.
    double attachOffsetX = 0.3;
    double attachOffsetY = 0.0;
    double attachOffsetZ = 0.0;
    bool attachFollowHeading = true;

    CommandLine cmd(__FILE__);
    cmd.AddValue("verbose", "Enable logging", verbose);
    cmd.AddValue("tracing", "Enable pcap tracing", tracing);
    cmd.AddValue("caching", "Enable caching of propagation delay and loss", caching);
    cmd.AddValue("environment", "Xml file of environment", environment);
    cmd.AddValue("channel", "The WiFi channel number", wifi_channel_num);
    cmd.AddValue("simEndTimeSec", "The total simulation time", sim_end_time_sec);
    cmd.AddValue("channelWidth", "The WiFi channel width in MHz", channel_width);
    cmd.AddValue("fixedCoherenceTimeMs", "The fixed coherence time in msec", fixed_coherence_time_ms);
    cmd.AddValue("echoIntervalMs",
                "Echo (packet/CSI) interval in msec; 5 = 200 pkt/s micro-Doppler "
                "rate. With caching enabled the propagation cache serves the same "
                "CFR for every packet inside the server validity window (Tc), so for "
                "unique CSI samples set fixedCoherenceTimeMs strictly below this "
                "interval (cache validity is inclusive at end_time) or caching=false",
                echoIntervalMs);
    cmd.AddValue("serverAddress",
                "ZMQ address of the ns3sionna router (default tcp://localhost:5555); "
                "point at a dedicated router instance (e.g. started with a different "
                "--rt-mode) to test other RT presets without restarting shared routers",
                serverAddress);
    cmd.AddValue("passiveMesh", "Passive scatterer OBJ mesh file (relative to the scene folder); empty disables passive objects (unless passiveAnimManifest is set)", passiveMesh);
    cmd.AddValue("passiveAnimManifest", "Passive object walk-animation manifest (JSON); mutually exclusive with passiveMesh", passiveAnimManifest);
    cmd.AddValue("passiveId", "Passive object ID (>= 1000000)", passiveId);
    cmd.AddValue("passiveMaterial", "Passive object radio material (empty -> server default human_body)", passiveMaterial);
    cmd.AddValue("passiveSpeed", "Passive object constant travel speed [m/s]", passiveSpeed);
    cmd.AddValue("passiveWaypoints", "Passive object waypoints: x,y,z[:pause];x,y,z[:pause];... (AABB-center positions)", passiveWaypoints);
    cmd.AddValue("passiveAlignHeading", "Rotate the passive mesh to face its travel direction", passiveAlignHeading);
    cmd.AddValue("attachOffsetX", "Phone attachment offset X in the human's local frame (forward) [m]", attachOffsetX);
    cmd.AddValue("attachOffsetY", "Phone attachment offset Y in the human's local frame (left) [m]", attachOffsetY);
    cmd.AddValue("attachOffsetZ", "Phone attachment offset Z in the human's local frame (up) [m]", attachOffsetZ);
    cmd.AddValue("attachFollowHeading", "Rotate the phone attachment offset with the travel heading (body-mounted)", attachFollowHeading);
    cmd.Parse(argc, argv);

    // Same cache-duplication guard as the sensing example: Tc >= echo interval
    // collapses the per-packet CSI stream onto duplicate samples.
    if (caching && echoIntervalMs < 12
        && (fixed_coherence_time_ms == 0
            || fixed_coherence_time_ms >= echoIntervalMs))
    {
        std::cerr << "WARNING: caching enabled with echoIntervalMs="
                  << echoIntervalMs << " and fixedCoherenceTimeMs="
                  << fixed_coherence_time_ms << ": the propagation cache "
                     "will serve duplicate CFRs within the Tc window. For a "
                     "unique per-packet CSI stream (e.g. 200 pkt/s micro-Doppler "
                     "runs) set --fixedCoherenceTimeMs strictly below the "
                     "echo interval or --caching=false." << std::endl;
    }

    if (verbose)
    {
        LogComponentEnable("ExampleSionnaMicroDopplerAttachedPhone", LOG_INFO);
        LogComponentEnable("SionnaPropagationDelayModel", LOG_INFO);
        LogComponentEnable("SionnaPropagationLossModel", LOG_INFO);
        LogComponentEnable("SionnaPropagationCache", LOG_INFO);
        LogComponentEnable("SionnaSpectrumPropagationLossModel", LOG_INFO);
    }

    std::cout << "Example: micro-Doppler of an attached phone (phone = STA/RX co-moving "
              << "with a passive walking human, AP = static TX)" << std::endl << std::endl;

    SionnaHelper sionnaHelper(environment, serverAddress);

    // Create nodes.  The STA is the phone (RX, attached to the human); the AP is
    // the static transmitter (TX).
    NodeContainer wifiStaNode;   // phone (RX)
    wifiStaNode.Create(1);

    NodeContainer wifiApNode;    // AP (TX)
    wifiApNode.Create(1);

    Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phy/ChannelWidth", UintegerValue (channel_width));

    Ptr<SionnaPropagationCache> propagationCache = CreateObject<SionnaPropagationCache>();
    propagationCache->SetSionnaHelper(sionnaHelper);
    propagationCache->SetCaching(caching);

    Ptr<MultiModelSpectrumChannel> spectrumChannel =
        CreateObject<MultiModelSpectrumChannel>();

    Ptr<SionnaPropagationLossModel> lossModel = CreateObject<SionnaPropagationLossModel>();
    lossModel->SetPropagationCache(propagationCache);

    spectrumChannel->AddPropagationLossModel(lossModel);

    // SISO only
    Ptr<SionnaSpectrumPropagationLossModel> spectrumLossModel = CreateObject<SionnaSpectrumPropagationLossModel>();
    spectrumLossModel->SetPropagationCache(propagationCache);

    spectrumChannel->AddSpectrumPropagationLossModel(spectrumLossModel);

    Ptr<SionnaPropagationDelayModel> delayModel = CreateObject<SionnaPropagationDelayModel>();
    delayModel->SetPropagationCache(propagationCache);
    spectrumChannel->SetPropagationDelayModel(delayModel);

    // Match the ns-3.40 Wi-Fi receiver's default noise figure in the HE adapter.
    constexpr double receiverNoiseFigureDb = 7.0;
    spectrumLossModel->SetReceiverNoiseFigureDb(receiverNoiseFigureDb);
    SpectrumWifiPhyHelper spectrumPhy;
    spectrumPhy.Set("RxNoiseFigure", DoubleValue(receiverNoiseFigureDb));
    spectrumPhy.SetChannel(spectrumChannel);
    spectrumPhy.SetErrorRateModel("ns3::NistErrorRateModel");
    spectrumPhy.Set("TxPowerStart", DoubleValue(20));
    spectrumPhy.Set("TxPowerEnd", DoubleValue(20));

    WifiMacHelper mac;
    Ssid ssid = Ssid("ns-3-ssid");

    WifiHelper wifi;

    WifiStandard wifi_standard = WIFI_STANDARD_80211ax; // WIFI6
    wifi.SetStandard(wifi_standard);

    std::string channelStr = "{" + std::to_string(wifi_channel_num) + ", " + std::to_string(channel_width) + ", BAND_5GHZ, 0}";

    std::string wifiManager("Ideal");
    uint32_t rtsThreshold = 999999; // disabled even for large A-MPDU
    wifi.SetRemoteStationManager("ns3::" + wifiManager + "WifiManager",
                                 "RtsCtsThreshold",
                                 UintegerValue(rtsThreshold));

    NetDeviceContainer staDevices;
    mac.SetType("ns3::StaWifiMac", "Ssid", SsidValue(ssid), "ActiveProbing", BooleanValue(false));
    spectrumPhy.Set("ChannelSettings", StringValue(channelStr));
    staDevices = wifi.Install(spectrumPhy, mac, wifiStaNode);

    NetDeviceContainer apDevices;
    mac.SetType("ns3::ApWifiMac", "Ssid", SsidValue(ssid), "BeaconGeneration", BooleanValue(true),
        "BeaconInterval", TimeValue(Seconds(5.120)), "EnableBeaconJitter", BooleanValue(false));
    spectrumPhy.Set("ChannelSettings", StringValue(channelStr));
    apDevices = wifi.Install(spectrumPhy, mac, wifiApNode);

    // Mobility configuration.  Both nodes use constant-position mobility on the
    // ns-3 side: the AP is genuinely static, and the phone has no independent
    // motion of its own -- its co-moving position is computed server-side from
    // the attachment (parent_pos + R_z(heading)*offset) and fed back into this
    // mobility model with each CSI response (see header).  The initial position
    // below is only the starting point before the first feedback.
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::SionnaMobilityModel",
                              "Model",
                              EnumValue(SionnaMobilityModel::MODEL_CONSTANT_POSITION));
    mobility.Install(wifiApNode);
    mobility.Install(wifiStaNode);

    auto staMobility = wifiStaNode.Get(0)->GetObject<SionnaMobilityModel>();
    auto apMobility = wifiApNode.Get(0)->GetObject<SionnaMobilityModel>();

    // The phone (STA) is the scenario's only echo server; keep a direct handle
    // for the RX trace (see g_rxNode).
    g_rxNode = wifiStaNode.Get(0);

    // Initial positions.  The AP sits at the analysis reference position; the
    // phone's initial position is only a starting point (the server feeds the
    // co-moving position back with each CSI response).
    apMobility->SetPosition(Vector(1.0, 2.0, 1.0));
    staMobility->SetPosition(Vector(2.2, 3.9, 0.86));

    // Set up Internet stack and assign IP addresses
    InternetStackHelper stack;
    stack.Install(wifiApNode);
    stack.Install(wifiStaNode);

    Ipv4AddressHelper address;

    address.SetBase("10.1.1.0", "255.255.255.0");
    Ipv4InterfaceContainer wifiStaInterfaces = address.Assign(staDevices);
    Ipv4InterfaceContainer wifiApInterfaces = address.Assign(apDevices);

    // Set up applications.  Downlink: the AP (TX) is the echo client, the phone
    // (RX) is the echo server; each echo packet the phone receives carries the
    // AP->phone CFR in its CFRTag.
    UdpEchoServerHelper echoServer(9);

    ApplicationContainer serverApps = echoServer.Install(wifiStaNode);
    serverApps.Start(Seconds(1.0));
    serverApps.Stop(Seconds(30.0));

    // App layer tracing of RX events (on the phone) to capture CSI
    Config::Connect("/NodeList/*/ApplicationList/*/$ns3::UdpEchoServer/RxWithAddresses",
                    MakeCallback(&RxTraceWithAddresses));

    Ipv4Address phone_ip_addr = wifiStaInterfaces.GetAddress(0);

    UdpEchoClientHelper echoClient(phone_ip_addr, 9);
    echoClient.SetAttribute("MaxPackets", UintegerValue(1000000));
    echoClient.SetAttribute("Interval", TimeValue(MilliSeconds(echoIntervalMs)));
    echoClient.SetAttribute("PacketSize", UintegerValue(1024));

    ApplicationContainer clientApps = echoClient.Install(wifiApNode);
    clientApps.Start(Seconds(1.0));
    clientApps.Stop(Seconds(sim_end_time_sec));

    Ipv4GlobalRoutingHelper::PopulateRoutingTables();

    // set center frequency for Sionna
    double fc = get_center_freq(apDevices.Get(0));

    // set center frequency & bandwidth for Sionna
    sionnaHelper.Configure(fc, channel_width,
        getFFTSize(wifi_standard, channel_width), getSubcarrierSpacing(wifi_standard), fixed_coherence_time_ms);
    sionnaHelper.SetMode(SionnaHelper::MODE_P2P); // compute CSI for P2P only; no look-ahead computation

    // Tracing
    if (tracing)
    {
        std::cout << "Writing pcap files ..." << std::endl;
        spectrumPhy.SetPcapDataLinkType(WifiPhyHelper::DLT_IEEE802_11_RADIO);
        spectrumPhy.EnablePcap("example-sionna-micro-doppler-attached-phone", apDevices.Get(0));
    }

    // Simulation end
    Simulator::Stop(Seconds(sim_end_time_sec));

    // Passive scatterer (the walking human) + the phone attachment.  The human
    // is a non-radio mesh animated by the walk manifest; the phone (STA) is
    // attached to it so the server co-moves the phone with the human.
    if (!passiveMesh.empty() || !passiveAnimManifest.empty())
    {
        if (!passiveMesh.empty() && !passiveAnimManifest.empty())
        {
            throw std::invalid_argument("passiveMesh and passiveAnimManifest are mutually exclusive");
        }
        if (passiveWaypoints.empty())
        {
            throw std::invalid_argument("passiveMesh/passiveAnimManifest requires passiveWaypoints");
        }
        SionnaHelper::SionnaPassiveObject passive;
        passive.id = passiveId;
        passive.meshFile = passiveMesh;
        passive.animationManifest = passiveAnimManifest;
        passive.material = passiveMaterial;
        passive.speed = passiveSpeed;
        passive.alignToHeading = passiveAlignHeading;

        // Waypoints: "x,y,z[:pause];x,y,z[:pause];..."
        std::istringstream waypointsStream(passiveWaypoints);
        std::string waypointToken;
        while (std::getline(waypointsStream, waypointToken, ';'))
        {
            if (waypointToken.empty())
            {
                continue;
            }
            std::istringstream waypointStream(waypointToken);
            std::string coordinate;
            std::vector<double> values;
            while (std::getline(waypointStream, coordinate, ','))
            {
                // optional ":pause" suffix on the z coordinate
                std::size_t pausePos = coordinate.find(':');
                if (pausePos != std::string::npos)
                {
                    values.push_back(std::stod(coordinate.substr(0, pausePos)));
                    values.push_back(std::stod(coordinate.substr(pausePos + 1)));
                }
                else
                {
                    values.push_back(std::stod(coordinate));
                }
            }
            if (values.size() < 3)
            {
                throw std::invalid_argument("passiveWaypoints entry needs at least x,y,z: '" + waypointToken + "'");
            }
            double pause = (values.size() >= 4) ? values[3] : 0.0;
            passive.waypoints.emplace_back(Vector(values[0], values[1], values[2]), pause);
        }
        if (passive.waypoints.empty())
        {
            throw std::invalid_argument("passiveWaypoints contains no waypoints");
        }

        // Attach the phone (STA/RX) to the human.  The phone node id is the STA's
        // id; the server validates it exists and co-moves it with the human.
        uint32_t phoneNodeId = wifiStaNode.Get(0)->GetId();
        SionnaHelper::SionnaPassiveAttachment attachment;
        attachment.nodeId = phoneNodeId;
        attachment.offset = Vector(attachOffsetX, attachOffsetY, attachOffsetZ);
        attachment.followHeading = attachFollowHeading;
        passive.attachments.push_back(attachment);

        sionnaHelper.AddPassiveObject(passive);
        std::cout << "Passive object " << passiveId
                  << (passiveAnimManifest.empty() ? ": mesh=" + passiveMesh
                                                  : ": animation=" + passiveAnimManifest)
                  << ", speed=" << passiveSpeed << " m/s, waypoints=" << passive.waypoints.size()
                  << ", attaches phone (node " << phoneNodeId << ") offset=("
                  << attachOffsetX << "," << attachOffsetY << "," << attachOffsetZ
                  << ") followHeading=" << (attachFollowHeading ? "true" : "false")
                  << std::endl;
    }
    else
    {
        std::cerr << "WARNING: no passive object configured; the phone has no parent to "
                  << "attach to and will remain at its initial position." << std::endl;
    }

    sionnaHelper.Start();

    Simulator::Run();
    Simulator::Destroy();

    propagationCache->PrintStats();
    sionnaHelper.Destroy();

    ofs_csi.close();
    ofs_pl.close();
    ofs_tp.close();
    std::cout << "CSI results can be found in: " << csiFname << std::endl;
    std::cout << "For the micro-Doppler spectrogram run: "
              << "python3 examples/example-sionna-micro-doppler-attached-phone.py <run_dir>"
              << std::endl;

    return 0;
}