#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/sionna-helper.h"
#include "ns3/sionna-mobility-model.h"
#include "ns3/sionna-propagation-cache.h"
#include "ns3/sionna-propagation-delay-model.h"
#include "ns3/sionna-propagation-loss-model.h"
#include "ns3/spectrum-module.h"
#include "ns3/wifi-module.h"

#include <cmath>
#include <complex>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <vector>

using namespace ns3;

int
main(int argc, char* argv[])
{
    bool irs = true;
    bool switchProfile = false;
    bool movingRx = false;
    bool mimo = false;
    bool dropControl = false;
    double inBandDelayMs = -1;
    double azimuth = 0;
    double elevation = 0;
    double roll = 0;
    double x = 0.1;
    double y = 2.0;
    double z = 1.0;
    double secondPhase = 0;
    double focusOffset = 0;
    std::string focusTarget;
    std::string irsWallPaths;
    std::string serverUrl = "tcp://127.0.0.1:5555";
    std::string cfrCsv;

    CommandLine cmd(__FILE__);
    cmd.AddValue("irs", "Enable the static passive IRS", irs);
    cmd.AddValue("switchProfile", "Switch the IRS profile after prefetching lookahead CSI", switchProfile);
    cmd.AddValue("inBandDelayMs", "IRS controller processing delay in ms (-1 selects out-of-band)",
                 inBandDelayMs);
    cmd.AddValue("dropControl", "Address the command to an absent Wi-Fi device", dropControl);
    cmd.AddValue("irsWallPaths", "Use the wall scene with direct, before, after, both, full, double or all IRS paths",
                 irsWallPaths);
    cmd.AddValue("movingRx", "Move the lookahead receiver along +X at 10 m/s", movingRx);
    cmd.AddValue("mimo", "Use two copolarized ports at TX and RX", mimo);
    cmd.AddValue("x", "Panel center x in meters", x);
    cmd.AddValue("y", "Panel center y in meters", y);
    cmd.AddValue("z", "Panel center z in meters", z);
    cmd.AddValue("azimuth", "Panel azimuth in degrees", azimuth);
    cmd.AddValue("elevation", "Panel elevation in degrees", elevation);
    cmd.AddValue("roll", "Panel roll in degrees", roll);
    cmd.AddValue("secondPhase", "Second cell phase in radians", secondPhase);
    cmd.AddValue("focusTarget", "At the switch, focus on node or on point (2.4, 2.25, 1.0)", focusTarget);
    cmd.AddValue("focusOffset", "Common phase offset for the focus in radians", focusOffset);
    cmd.AddValue("serverUrl", "ZeroMQ server URL", serverUrl);
    cmd.AddValue("cfrCsv", "CSV output for normalized complex CFR by subcarrier", cfrCsv);
    cmd.Parse(argc, argv);
    NS_ABORT_MSG_IF(!std::isfinite(inBandDelayMs) || (inBandDelayMs < 0 && inBandDelayMs != -1),
                    "In-band processing delay must be nonnegative");
    const bool inBand = inBandDelayMs >= 0;
    NS_ABORT_MSG_IF(inBand && (!movingRx || !switchProfile || !focusTarget.empty()),
                    "In-band example requires a moving receiver and an explicit profile switch");
    NS_ABORT_MSG_IF(dropControl && !inBand, "Dropping the control frame requires in-band control");
    NS_ABORT_MSG_IF(switchProfile && !irs, "A profile switch requires an IRS");
    NS_ABORT_MSG_IF(movingRx && !switchProfile, "The moving receiver requires the lookahead switch example");
    NS_ABORT_MSG_IF(!focusTarget.empty() && (!switchProfile || (focusTarget != "node" && focusTarget != "point")),
                    "Focus requires the lookahead switch example and target node or point");

    const bool wallScene = !irsWallPaths.empty();
    const std::map<std::string, uint32_t> wallMasks{
        {"direct", SionnaHelper::IRS_DIRECT},
        {"before", SionnaHelper::IRS_WALL_BEFORE},
        {"after", SionnaHelper::IRS_WALL_AFTER},
        {"both", SionnaHelper::IRS_WALL_BEFORE | SionnaHelper::IRS_WALL_AFTER},
        {"full", SionnaHelper::IRS_DIRECT | SionnaHelper::IRS_WALL_BEFORE | SionnaHelper::IRS_WALL_AFTER},
        {"double", SionnaHelper::IRS_WALL_BOTH_SIDES},
        {"all", SionnaHelper::IRS_DIRECT | SionnaHelper::IRS_WALL_BEFORE |
                    SionnaHelper::IRS_WALL_AFTER | SionnaHelper::IRS_WALL_BOTH_SIDES},
    };
    NS_ABORT_MSG_IF(wallScene && (!wallMasks.count(irsWallPaths) || !irs || inBand),
                    "The wall fixture requires a valid IRS path selection");
    if (wallScene)
    {
        x = 0;
        y = 0;
        z = 1.5;
    }

    NodeContainer nodes;
    nodes.Create(inBand ? 3 : 2);
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::SionnaMobilityModel");
    mobility.Install(nodes.Get(0));
    if (movingRx)
    {
        mobility.SetMobilityModel("ns3::SionnaMobilityModel",
                                  "Model", EnumValue(SionnaMobilityModel::MODEL_RANDOM_WALK),
                                  "Mode", EnumValue(SionnaMobilityModel::MODE_TIME),
                                  "Time", TimeValue(Seconds(1)),
                                  "Speed", StringValue("ns3::ConstantRandomVariable[Constant=10.0]"),
                                  "Direction", StringValue("ns3::ConstantRandomVariable[Constant=0.0]"));
    }
    mobility.Install(nodes.Get(1));
    auto tx = nodes.Get(0)->GetObject<MobilityModel>();
    auto rx = nodes.Get(1)->GetObject<MobilityModel>();
    tx->SetPosition(wallScene ? Vector(2, -1, 1.5) : Vector(1, 1.5, 1));
    rx->SetPosition(wallScene ? Vector(3, 0.5, 1.5) : Vector(2, 2.5, 1));

    if (inBand)
    {
        MobilityHelper controllerMobility;
        controllerMobility.SetMobilityModel("ns3::SionnaMobilityModel");
        controllerMobility.Install(nodes.Get(2));
        nodes.Get(2)->GetObject<MobilityModel>()->SetPosition(Vector(x + 0.35, y, z));
    }

    const bool twoWalls = irsWallPaths == "double" || irsWallPaths == "all";
    const std::string wallSceneFile = twoWalls ? "irs_wall/two_walls.xml" : "irs_wall/scene.xml";
    SionnaHelper helper(wallScene ? wallSceneFile : "simple_room/simple_room.xml", serverUrl);
    helper.SetMode(switchProfile ? SionnaHelper::MODE_P2MP_LAH : SionnaHelper::MODE_P2P);
    const int lookaheadLinks = inBand ? 6 : 3;
    helper.SetSubMode(switchProfile ? lookaheadLinks : SionnaHelper::SUB_MODE_IGNORED);
    helper.Configure(inBand ? 5200 : 5210, 20, 256, 78125, switchProfile ? 10 : 0);
    helper.ConfigureTransmitArray(1, mimo ? 2 : 1, 0.5, 0.5, "iso", "V");
    helper.ConfigureReceiveArray(1, mimo ? 2 : 1, 0.5, 0.5, "iso", "V");
    helper.ConfigureNodeOrientation(nodes.Get(0)->GetId(), 0, 0, 0);
    helper.ConfigureNodeOrientation(nodes.Get(1)->GetId(), mimo ? 90 : 0, 0, 0);
    if (irs)
    {
        helper.ConfigurePassiveIrs(Vector(x, y, z), azimuth, elevation, roll,
                                   1, 2, 0.025, 0.025, {0, secondPhase}, 0.8);
    }

    if (wallScene)
    {
        std::vector<SionnaHelper::PassiveIrsWall> walls;
        const auto mask = wallMasks.at(irsWallPaths);
        if (mask != SionnaHelper::IRS_DIRECT)
        {
            walls.push_back({Vector(2.25, 2, 1.5), -90, 4, 3, {0.45, -0.3}});
        }
        if (twoWalls)
        {
            walls.push_back({Vector(2.25, -2, 1.5), 90, 4, 3, {0.32, 0.17}});
        }
        helper.ConfigurePassiveIrsPropagation(mask, walls);
    }

    auto cache = CreateObject<SionnaPropagationCache>();
    cache->SetSionnaHelper(helper);
    if (movingRx)
    {
        cache->SetOptimize(false);
    }
    helper.Start();
    auto reportChannel = [&](const std::string& sample = "") {
        // The link-budget path also propagates the cached RX pose back to ns-3.
        if (movingRx)
        {
            cache->GetPropagationLoss(tx, rx, 0.0);
        }
        const auto observation = cache->GetPropagationChannelSample(tx, rx);
        const auto& channel = observation.channel;
        std::cout << "irs=" << irs << " delay_ns=" << observation.propagationDelay.GetNanoSeconds()
                  << " wb_loss_db=" << std::setprecision(std::numeric_limits<double>::max_digits10)
                  << observation.widebandLossDb
                  << " center_cfr=" << channel.Get(channel.GetNumSubcarriers() / 2, 0, 0) << '\n';
        if (movingRx)
        {
            const auto pose = rx->GetPosition();
            std::cout << "sample=" << (sample.empty() ? "after" : sample)
                      << " time_ns=" << Simulator::Now().GetNanoSeconds()
                      << " rx_x_m=" << pose.x << " rx_y_m=" << pose.y << " rx_z_m=" << pose.z << '\n';
        }
        if (!cfrCsv.empty())
        {
            NS_ABORT_MSG_IF(observation.frequencies.size() != channel.GetNumSubcarriers(),
                            "CFR and frequency dimensions differ");
            std::ofstream output(sample.empty() ? cfrCsv : cfrCsv + "." + sample);
            output << std::setprecision(std::numeric_limits<double>::max_digits10);
            output << "offset_hz,real,imag,rx_port,tx_port,csi_time_ns,irs_revision,delay_ns,wb_loss_db\n";
            for (uint32_t tone = 0; tone < channel.GetNumSubcarriers(); ++tone)
            {
                for (uint32_t rxPort = 0; rxPort < channel.GetNumRxAntennas(); ++rxPort)
                {
                    for (uint32_t txPort = 0; txPort < channel.GetNumTxAntennas(); ++txPort)
                    {
                        const auto value = channel.Get(tone, rxPort, txPort);
                        output << observation.frequencies[tone] << ',' << value.real() << ',' << value.imag()
                               << ',' << rxPort << ',' << txPort << ',' << observation.timestamp.GetNanoSeconds()
                               << ',';
                        if (observation.irsProfileRevision)
                        {
                            output << *observation.irsProfileRevision;
                        }
                        output << ',' << observation.propagationDelay.GetNanoSeconds() << ','
                               << observation.widebandLossDb << '\n';
                    }
                }
            }
            output.close();
            NS_ABORT_MSG_IF(!output, "Could not write CFR to " << cfrCsv);
        }
    };

    if (inBand)
    {
        // The controller is a third node on the same simulated 5.20 GHz channel.
        // Legacy OFDM makes the control transmission independent of the data stream count.
        auto channel = CreateObject<MultiModelSpectrumChannel>();
        auto loss = CreateObject<SionnaPropagationLossModel>();
        loss->SetPropagationCache(cache);
        channel->AddPropagationLossModel(loss);
        auto delay = CreateObject<SionnaPropagationDelayModel>();
        delay->SetPropagationCache(cache);
        channel->SetPropagationDelayModel(delay);
        SpectrumWifiPhyHelper phy;
        phy.SetChannel(channel);
        phy.Set("ChannelSettings", StringValue("{40, 20, BAND_5GHZ, 0}"));
        phy.Set("TxPowerStart", DoubleValue(30));
        phy.Set("TxPowerEnd", DoubleValue(30));
        WifiHelper wifi;
        wifi.SetStandard(WIFI_STANDARD_80211a);
        wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
                                     "DataMode", StringValue("OfdmRate6Mbps"),
                                     "ControlMode", StringValue("OfdmRate6Mbps"));
        WifiMacHelper mac;
        mac.SetType("ns3::AdhocWifiMac");
        NodeContainer controlNodes(nodes.Get(0), nodes.Get(2));
        const auto devices = wifi.Install(phy, mac, controlNodes);
        wifi.AssignStreams(devices, 10);

        const Time reconfigurationDelay = Seconds(inBandDelayMs / 1000);
        const auto controller = nodes.Get(2);
        // Observe reception and deliberately queue the boundary lookup before the
        // helper queues its activation event at the same simulation time.
        Node::ProtocolHandler observe(
            [&](Ptr<NetDevice>, Ptr<const Packet>, uint16_t, const Address&, const Address&,
                NetDevice::PacketType) {
                std::cout << "control_rx_ns=" << Simulator::Now().GetNanoSeconds() << '\n';
                reportChannel("received");
                if (!reconfigurationDelay.IsZero())
                {
                    Simulator::Schedule(reconfigurationDelay - TimeStep(1),
                                        [&]() { reportChannel("deadline_minus_tick"); });
                }
                Simulator::Schedule(reconfigurationDelay, [&]() { reportChannel(); });
                Simulator::Schedule(reconfigurationDelay + MilliSeconds(10),
                                    [&]() { reportChannel("future"); });
            });
        controller->RegisterProtocolHandler(observe, SionnaHelper::IRS_CONTROL_PROTOCOL, devices.Get(1));
        helper.InstallPassiveIrsInBandControl(devices.Get(1), reconfigurationDelay);

        reportChannel("initial");
        Simulator::Schedule(MilliSeconds(10), [&]() {
            reportChannel("sent");
            const auto destination = dropControl ? Mac48Address("02:00:00:00:ff:ff")
                                                 : Mac48Address::ConvertFrom(devices.Get(1)->GetAddress());
            NS_ABORT_MSG_IF(!helper.SendPassiveIrsProfile(devices.Get(0), destination,
                                                        {0, secondPhase + std::acos(-1.0)}),
                            "Wi-Fi device refused the control frame");
        });
        if (dropControl)
        {
            Simulator::Schedule(MilliSeconds(10) + reconfigurationDelay + MilliSeconds(2),
                                [&]() { reportChannel(); });
        }
        Simulator::Stop(reconfigurationDelay + MilliSeconds(60));
        Simulator::Run();
        controller->UnregisterProtocolHandler(observe);
    }
    else if (switchProfile)
    {
        const auto initial = cache->GetPropagationCSI(tx, rx);
        std::vector<std::complex<double>> refreshed;
        NS_ABORT_MSG_IF(cache->GetStorageStatistics().snapshots != 3,
                        "Expected one current and two future CSI snapshots");
        Simulator::Schedule(MilliSeconds(10), [&]() {
            const auto oldProfile = cache->GetPropagationCSI(tx, rx);
            NS_ABORT_MSG_IF(!movingRx && oldProfile != initial,
                            "Forecast at the switch time differs from the static link");
            const auto before = cache->GetStorageStatistics().snapshots;
            NS_ABORT_MSG_IF(before != 2, "Expected two old-profile snapshots at the switch time");
            if (movingRx)
            {
                reportChannel("before");
            }

            if (focusTarget == "node")
            {
                helper.FocusPassiveIrs(nodes.Get(0), nodes.Get(1), focusOffset);
            }
            else if (focusTarget == "point")
            {
                helper.FocusPassiveIrs(nodes.Get(0), Vector(2.4, 2.25, 1.0), focusOffset);
            }
            else
            {
                helper.UpdatePassiveIrsProfile({0, secondPhase + std::acos(-1.0)});
            }
            refreshed = cache->GetPropagationCSI(tx, rx);
            NS_ABORT_MSG_IF(refreshed == oldProfile, "The fresh CSI still uses the old IRS profile");
            const auto after = cache->GetStorageStatistics().snapshots;
            NS_ABORT_MSG_IF(after != 3,
                            "Expected a fresh lookahead batch for the new IRS profile");
            std::cout << "switch_time_ns=" << Simulator::Now().GetNanoSeconds()
                      << " snapshots_before=" << before << " refreshed_snapshots=" << after << '\n';
            reportChannel();
        });
        Simulator::Schedule(MilliSeconds(20), [&]() {
            if (movingRx)
            {
                reportChannel("20ms");
            }
            else
            {
                NS_ABORT_MSG_IF(cache->GetPropagationCSI(tx, rx) != refreshed,
                                "A later forecast still uses the old IRS profile");
            }
        });
        if (movingRx)
        {
            Simulator::Schedule(MilliSeconds(30), [&]() { reportChannel("30ms"); });
        }
        Simulator::Run();
    }
    else
    {
        reportChannel();
    }
    helper.Destroy();
    Simulator::Destroy();
}
