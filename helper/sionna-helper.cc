/*
 * Copyright (c) 2024 Yannik Pilz
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Yannik Pilz <y.pilz@campus.tu-berlin.de>
 */

#include "sionna-helper.h"
#include <algorithm>
#include <chrono>
#include <limits>
#include <stdexcept>
#include <utility>
#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "../model/sionna-mobility-model.h"
#include "sionna-utils.h"

#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("SionnaHelper");

SionnaHelper::SionnaHelper(std::string environment, std::string zmq_url): m_zmq_url(zmq_url),
    m_environment(environment), m_zmq_context(1), m_zmq_socket(m_zmq_context, ZMQ_REQ)
{
    // Connect
    m_zmq_socket.connect(zmq_url);
    m_mode = MODE_P2MP_LAH;
    m_sub_mode = 1;
    // WiFi 6
    m_frequency = 5210;
    SetChannelBandwidth(80 * 3);
    m_fft_size = 1024 * 3;
    m_subcarrier_spacing = 78125;
    // Zero selects dynamic coherence-time calculation.
    m_fixed_coherence_time_ms = 0;
    m_time_evo_model = "position";

    std::cout << "Env: " << m_environment << std::endl;
}

SionnaHelper::~SionnaHelper()
{
    RemovePassiveIrsInBandControl();
}

void
SionnaHelper::SetFrequency(int frequency)
{
    m_frequency = frequency;
}

int
SionnaHelper::GetFrequency()
{
    return m_frequency;
}

void
SionnaHelper::SetChannelBandwidth(int channel_bw)
{
    m_channel_bw = channel_bw;

    // update noise floor
    static const double BOLTZMANN = 1.3803e-23;
    // Nt is the power of thermal noise in W
    double Nt = BOLTZMANN * 293 * channel_bw;
    // receiver noise Floor (W) which accounts for thermal noise and non-idealities of the receiver
    double m_noiseFigure = 5;
    double noiseFloor = m_noiseFigure * Nt;
    double noise = noiseFloor;

    m_noiseDbm = 10 * std::log10(noise/1e-3);
    //std::cout << "Noise floor for optimize: " << m_noiseDbm << " dBm" << std::endl;
}

void
SionnaHelper::SetFFTSize(int fft_size)
{
    m_fft_size = fft_size;
}

void
SionnaHelper::SetSubcarrierSpacing(int subcarrier_spacing)
{
    m_subcarrier_spacing = subcarrier_spacing;
}

void
SionnaHelper::SetMode(int mode)
{
    m_mode = mode;
}

void
SionnaHelper::SetSubMode(int sub_mode)
{
    m_sub_mode = sub_mode;
}

void
SionnaHelper::Configure(int frequency,
                        int channel_bw,
                        int fft_size,
                        int ofdm_subcarrier_spacing,
                        int fixed_coherence_time_ms)
{
    m_fixed_coherence_time_ms = fixed_coherence_time_ms;
    Configure(frequency, channel_bw, fft_size, ofdm_subcarrier_spacing);
}

void
SionnaHelper::Configure(int frequency, int channel_bw, int fft_size, int ofdm_subcarrier_spacing)
{
    NS_ASSERT_MSG(frequency >= 0, "Center frequency must be positive");
    NS_ASSERT_MSG(channel_bw >= 0 && channel_bw <= 10000, "Channel bandwidth must be between 0 and 10000 MHz");
    NS_ASSERT_MSG(fft_size >= 0, "FFT size must be positive");
    NS_ASSERT_MSG(ofdm_subcarrier_spacing >= 0, "OFDM subcarrier spacing must be positive");

    SetFrequency(frequency);
    SetChannelBandwidth(channel_bw * GUARD_MULTIPLIER); // effective channel bandwidth is 3x due to guard bands
    SetFFTSize(fft_size * GUARD_MULTIPLIER);
    SetSubcarrierSpacing(ofdm_subcarrier_spacing);

    std::cout << "ns3sionna configured with fc= " << frequency << "MHz, B=" << m_channel_bw
        << "MHz" << ", FFT=" << m_fft_size << ", Evo model:" << m_time_evo_model
        << ", FixedTc=" << m_fixed_coherence_time_ms << "ms" << std::endl;
}

void
SionnaHelper::ConfigureArray(AntennaArrayConfiguration& config,
                             uint32_t numRows,
                             uint32_t numColumns,
                             double verticalSpacing,
                             double horizontalSpacing,
                             const std::string& pattern,
                             const std::string& polarization)
{
    NS_ASSERT_MSG(numRows > 0 && numColumns > 0,
                  "Antenna-array rows and columns must be positive");
    NS_ASSERT_MSG(verticalSpacing > 0.0 && horizontalSpacing > 0.0,
                  "Antenna-array spacings must be positive");
    NS_ASSERT_MSG(!pattern.empty() && !polarization.empty(),
                  "Antenna pattern and polarization must be set");

    config.configured = true;
    config.numRows = numRows;
    config.numColumns = numColumns;
    config.verticalSpacing = verticalSpacing;
    config.horizontalSpacing = horizontalSpacing;
    config.pattern = pattern;
    config.polarization = polarization;
}

void
SionnaHelper::ConfigureTransmitArray(uint32_t numRows,
                                     uint32_t numColumns,
                                     double verticalSpacing,
                                     double horizontalSpacing,
                                     const std::string& pattern,
                                     const std::string& polarization)
{
    ConfigureArray(m_txArray,
                   numRows,
                   numColumns,
                   verticalSpacing,
                   horizontalSpacing,
                   pattern,
                   polarization);
}

void
SionnaHelper::ConfigureReceiveArray(uint32_t numRows,
                                    uint32_t numColumns,
                                    double verticalSpacing,
                                    double horizontalSpacing,
                                    const std::string& pattern,
                                    const std::string& polarization)
{
    ConfigureArray(m_rxArray,
                   numRows,
                   numColumns,
                   verticalSpacing,
                   horizontalSpacing,
                   pattern,
                   polarization);
}

void
SionnaHelper::ConfigureNodeOrientation(uint32_t nodeId,
                                       double azimuthDegrees,
                                       double elevationDegrees,
                                       double rollDegrees)
{
    NS_ASSERT_MSG(std::isfinite(azimuthDegrees) && std::isfinite(elevationDegrees) &&
                      std::isfinite(rollDegrees),
                  "Node orientation must be finite");
    m_nodeOrientations[nodeId] = {azimuthDegrees, elevationDegrees, rollDegrees};
}

void
SionnaHelper::ClearNodeOrientations()
{
    m_nodeOrientations.clear();
}

int64_t
SionnaHelper::AssignStreams(int64_t stream)
{
    if (stream < 0 || stream == std::numeric_limits<int64_t>::max())
    {
        throw std::invalid_argument("SionnaHelper: two nonnegative stream IDs required");
    }
    m_rtStream = static_cast<uint64_t>(stream);
    m_mobilityStream = m_rtStream + 1;
    return 2;
}

void
SionnaHelper::PopulateRandomness(ns3sionna::SimInitMessage& simulationInfo) const
{
    auto* randomness = simulationInfo.mutable_randomness();
    randomness->set_mapping_version(1);
    randomness->set_ns3_seed(RngSeedManager::GetSeed());
    randomness->set_ns3_run(RngSeedManager::GetRun());
    randomness->set_rt_stream(m_rtStream);
    randomness->set_mobility_stream(m_mobilityStream);
}

void
SionnaHelper::PopulateMimoConfiguration(ns3sionna::SimInitMessage& simulationInfo) const
{
    PopulateRandomness(simulationInfo);
    auto writeArrayConfig = [](const AntennaArrayConfiguration& source,
                               ns3sionna::AntennaArrayConfig* target) {
        target->set_num_rows(source.numRows);
        target->set_num_cols(source.numColumns);
        target->set_vertical_spacing(source.verticalSpacing);
        target->set_horizontal_spacing(source.horizontalSpacing);
        target->set_pattern(source.pattern);
        target->set_polarization(source.polarization);
    };
    if (m_txArray.configured)
    {
        writeArrayConfig(m_txArray, simulationInfo.mutable_tx_array());
    }
    if (m_rxArray.configured)
    {
        writeArrayConfig(m_rxArray, simulationInfo.mutable_rx_array());
    }

    for (auto& nodeInfo : *simulationInfo.mutable_nodes())
    {
        const auto orientation = m_nodeOrientations.find(nodeInfo.id());
        if (orientation != m_nodeOrientations.end())
        {
            auto* orientationMessage = nodeInfo.mutable_orientation();
            orientationMessage->set_azimuth(orientation->second.azimuthDegrees);
            orientationMessage->set_elevation(orientation->second.elevationDegrees);
            orientationMessage->set_roll(orientation->second.rollDegrees);
        }
    }
}

double
SionnaHelper::GetNoiseFloor()
{
    return m_noiseDbm;
}

void
SionnaHelper::RandomVariableStreamMessage(ns3sionna::SimInitMessage::NodeInfo::RandomWalkModel::RandomVariableStream* message,
                            Ptr<RandomVariableStream> random_variable)
{
    std::string random_variable_name = random_variable->GetInstanceTypeId().GetName();
    if (random_variable_name == "ns3::UniformRandomVariable")
    {
        ns3sionna::SimInitMessage::NodeInfo::RandomWalkModel::RandomVariableStream::Uniform* uniform = message->mutable_uniform();
        Ptr<UniformRandomVariable> uniform_variable = DynamicCast<UniformRandomVariable>(random_variable);
        uniform->set_min(uniform_variable->GetMin());
        uniform->set_max(uniform_variable->GetMax());
    }
    else if (random_variable_name == "ns3::ConstantRandomVariable")
    {
        ns3sionna::SimInitMessage::NodeInfo::RandomWalkModel::RandomVariableStream::Constant* constant = message->mutable_constant();
        Ptr<ConstantRandomVariable> constant_variable = DynamicCast<ConstantRandomVariable>(random_variable);
        constant->set_value(constant_variable->GetConstant());
    }
    else if (random_variable_name == "ns3::NormalRandomVariable")
    {
        ns3sionna::SimInitMessage::NodeInfo::RandomWalkModel::RandomVariableStream::Normal* normal = message->mutable_normal();
        Ptr<NormalRandomVariable> normal_variable = DynamicCast<NormalRandomVariable>(random_variable);
        normal->set_mean(normal_variable->GetMean());
        normal->set_variance(normal_variable->GetVariance());
    }
    else
    {
        NS_FATAL_ERROR("RandomVariableStream must be Uniform, Constant, or Normal.");
    }
}

void
SionnaHelper::ConfigurePassiveIrs(const Vector& center,
                                  double azimuthDegrees,
                                  double elevationDegrees,
                                  double rollDegrees,
                                  uint32_t rows,
                                  uint32_t columns,
                                  double rowPitchMeters,
                                  double columnPitchMeters,
                                  const std::vector<double>& phasesRadians,
                                  double reflectionEfficiency)
{
    const uint64_t cells = static_cast<uint64_t>(rows) * columns;
    if (cells == 0 || cells > 4096 || phasesRadians.size() != cells ||
        !std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z) ||
        !std::isfinite(azimuthDegrees) || !std::isfinite(elevationDegrees) ||
        !std::isfinite(rollDegrees) || !std::isfinite(rowPitchMeters) || rowPitchMeters <= 0 ||
        !std::isfinite(columnPitchMeters) || columnPitchMeters <= 0 ||
        !std::isfinite(reflectionEfficiency) || reflectionEfficiency < 0 ||
        reflectionEfficiency > 1)
    {
        throw std::invalid_argument("Invalid static passive IRS geometry, profile size or efficiency");
    }

    ns3sionna::PassiveIrsConfig panel;
    panel.set_x_m(center.x);
    panel.set_y_m(center.y);
    panel.set_z_m(center.z);
    panel.set_azimuth_deg(azimuthDegrees);
    panel.set_elevation_deg(elevationDegrees);
    panel.set_roll_deg(rollDegrees);
    panel.set_rows(rows);
    panel.set_columns(columns);
    panel.set_row_pitch_m(rowPitchMeters);
    panel.set_column_pitch_m(columnPitchMeters);
    panel.set_reflection_efficiency(reflectionEfficiency);
    for (double phase : phasesRadians)
    {
        if (!std::isfinite(phase))
        {
            throw std::invalid_argument("Static passive IRS phases must be finite");
        }
        panel.add_phase_rad(phase);
    }
    m_passiveIrs = std::move(panel);
}

void
SionnaHelper::ConfigurePassiveIrsPropagation(uint32_t paths,
                                            const std::vector<PassiveIrsWall>& walls)
{
    constexpr auto wallPaths = IRS_WALL_BEFORE | IRS_WALL_AFTER | IRS_WALL_BOTH_SIDES;
    if (!m_passiveIrs || paths == 0 || (paths & ~(IRS_DIRECT | wallPaths)) != 0 ||
        bool(paths & wallPaths) != !walls.empty() || walls.size() > 32)
    {
        throw std::invalid_argument("Invalid passive IRS path selection or wall list");
    }

    auto panel = *m_passiveIrs;
    panel.set_path_mask(paths);
    panel.clear_walls();
    for (const auto& wall : walls)
    {
        const auto center = wall.centerMeters;
        if (!std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z) ||
            !std::isfinite(wall.azimuthDegrees) || !std::isfinite(wall.widthMeters) ||
            !std::isfinite(wall.heightMeters) || wall.widthMeters <= 0 || wall.heightMeters <= 0 ||
            !std::isfinite(std::abs(wall.reflection)) || std::abs(wall.reflection) > 1)
        {
            throw std::invalid_argument("Invalid passive IRS wall geometry or reflection coefficient");
        }
        auto* entry = panel.add_walls();
        entry->set_x_m(center.x);
        entry->set_y_m(center.y);
        entry->set_z_m(center.z);
        entry->set_azimuth_deg(wall.azimuthDegrees);
        entry->set_width_m(wall.widthMeters);
        entry->set_height_m(wall.heightMeters);
        entry->set_reflection_real(wall.reflection.real());
        entry->set_reflection_imag(wall.reflection.imag());
    }
    m_passiveIrs = std::move(panel);
}

void
SionnaHelper::UpdatePassiveIrsProfile(const std::vector<double>& phasesRadians)
{
    if (phasesRadians.size() != m_activeIrsCells)
    {
        throw std::invalid_argument("Passive IRS update requires one phase per cell");
    }

    ApplyDueIrsProfiles();
    ns3sionna::IrsProfileUpdate update;
    for (double phase : phasesRadians)
    {
        if (!std::isfinite(phase))
        {
            throw std::invalid_argument("Passive IRS phases must be finite");
        }
        update.add_phase_rad(phase);
    }
    SendIrsProfileUpdate(std::move(update));
}

void
SionnaHelper::FocusPassiveIrs(Ptr<const Node> transmitter,
                              Ptr<const Node> receiver,
                              double phaseOffsetRadians)
{
    if (!transmitter || !receiver || !std::isfinite(phaseOffsetRadians))
    {
        throw std::invalid_argument("Passive IRS focus requires TX and RX nodes and a finite offset");
    }
    ApplyDueIrsProfiles();
    ns3sionna::IrsProfileUpdate update;
    auto* focus = update.mutable_focus();
    focus->set_tx_node(transmitter->GetId());
    focus->set_rx_node(receiver->GetId());
    focus->set_phase_offset_rad(phaseOffsetRadians);
    SendIrsProfileUpdate(std::move(update));
}

void
SionnaHelper::FocusPassiveIrs(Ptr<const Node> transmitter,
                              const Vector& targetPointMeters,
                              double phaseOffsetRadians)
{
    if (!transmitter || !std::isfinite(phaseOffsetRadians) ||
        !std::isfinite(targetPointMeters.x) || !std::isfinite(targetPointMeters.y) ||
        !std::isfinite(targetPointMeters.z))
    {
        throw std::invalid_argument("Passive IRS focus requires a TX node, finite target and finite offset");
    }
    ApplyDueIrsProfiles();
    ns3sionna::IrsProfileUpdate update;
    auto* focus = update.mutable_focus();
    focus->set_tx_node(transmitter->GetId());
    focus->set_phase_offset_rad(phaseOffsetRadians);
    auto* point = focus->mutable_point();
    point->set_x_m(targetPointMeters.x);
    point->set_y_m(targetPointMeters.y);
    point->set_z_m(targetPointMeters.z);
    SendIrsProfileUpdate(std::move(update));
}

void
SionnaHelper::InstallPassiveIrsInBandControl(Ptr<NetDevice> receiver, Time delay)
{
    if (!receiver || !receiver->GetNode() || delay < Time(0) ||
        m_activeIrsCells == 0 || m_irsControlNode)
    {
        throw std::invalid_argument(
            "IRS in-band control requires an active panel, one receiver and a nonnegative delay");
    }
    m_irsControlNode = receiver->GetNode();
    m_irsReconfigurationDelay = delay;
    m_irsControlNode->RegisterProtocolHandler(
        MakeCallback(&SionnaHelper::ReceivePassiveIrsProfile, this),
        IRS_CONTROL_PROTOCOL,
        receiver);
}

bool
SionnaHelper::SendPassiveIrsProfile(Ptr<NetDevice> sender,
                                   const Address& destination,
                                   const std::vector<double>& phasesRadians)
{
    if (!sender || phasesRadians.empty() ||
        !std::all_of(phasesRadians.begin(), phasesRadians.end(),
                     [](double phase) { return std::isfinite(phase); }))
    {
        throw std::invalid_argument("IRS in-band control requires a sender and finite phases");
    }

    ns3sionna::IrsProfileUpdate update;
    for (double phase : phasesRadians)
    {
        update.add_phase_rad(phase);
    }
    if (update.ByteSizeLong() > sender->GetMtu())
    {
        throw std::invalid_argument("IRS control frame exceeds the sender MTU");
    }
    const auto bytes = update.SerializeAsString();
    auto packet = Create<Packet>(reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size());
    return sender->Send(packet, destination, IRS_CONTROL_PROTOCOL);
}

void
SionnaHelper::ReceivePassiveIrsProfile(Ptr<NetDevice>,
                                      Ptr<const Packet> packet,
                                      uint16_t,
                                      const Address&,
                                      const Address&,
                                      NetDevice::PacketType)
{
    std::vector<uint8_t> bytes(packet->GetSize());
    packet->CopyData(bytes.data(), bytes.size());
    ns3sionna::IrsProfileUpdate update;
    if (bytes.empty() || !update.ParseFromArray(bytes.data(), bytes.size()) ||
        update.revision() != 0 || update.time_ns() != 0 || update.has_focus() ||
        static_cast<uint32_t>(update.phase_rad_size()) != m_activeIrsCells ||
        !std::all_of(update.phase_rad().begin(), update.phase_rad().end(),
                     [](double phase) { return std::isfinite(phase); }))
    {
        NS_LOG_WARN("Ignoring invalid IRS control frame");
        return;
    }

    const bool schedule = m_pendingIrsProfiles.empty();
    m_pendingIrsProfiles.push_back({Simulator::Now() + m_irsReconfigurationDelay, std::move(update)});
    if (m_irsReconfigurationDelay.IsZero())
    {
        ApplyDueIrsProfiles();
    }
    else if (schedule)
    {
        m_irsActivationEvent = Simulator::Schedule(m_irsReconfigurationDelay,
                                                   &SionnaHelper::ApplyDueIrsProfiles,
                                                   this);
    }
}

void
SionnaHelper::ApplyDueIrsProfiles()
{
    const Time now = Simulator::Now();
    if (m_pendingIrsProfiles.empty() || m_pendingIrsProfiles.front().activation > now)
    {
        return;
    }

    m_irsActivationEvent.Cancel();
    do
    {
        auto update = std::move(m_pendingIrsProfiles.front().update);
        m_pendingIrsProfiles.pop_front();
        SendIrsProfileUpdate(std::move(update));
    } while (!m_pendingIrsProfiles.empty() && m_pendingIrsProfiles.front().activation <= now);

    if (!m_pendingIrsProfiles.empty())
    {
        m_irsActivationEvent = Simulator::Schedule(m_pendingIrsProfiles.front().activation - now,
                                                   &SionnaHelper::ApplyDueIrsProfiles,
                                                   this);
    }
}

void
SionnaHelper::RemovePassiveIrsInBandControl()
{
    if (!m_pendingIrsProfiles.empty())
    {
        m_irsActivationEvent.Cancel();
        m_pendingIrsProfiles.clear();
    }
    if (m_irsControlNode)
    {
        m_irsControlNode->UnregisterProtocolHandler(
            MakeCallback(&SionnaHelper::ReceivePassiveIrsProfile, this));
        m_irsControlNode = nullptr;
    }
}

void
SionnaHelper::SendIrsProfileUpdate(ns3sionna::IrsProfileUpdate update)
{
    if (m_activeIrsCells == 0)
    {
        throw std::invalid_argument("Passive IRS update requires an active panel");
    }
    update.set_revision(m_irsRevision + 1);
    update.set_time_ns(Simulator::Now().GetNanoSeconds());

    ns3sionna::Wrapper wrapper;
    wrapper.mutable_irs_profile_update()->Swap(&update);
    ns3sionna::Wrapper reply;
    try
    {
        const auto bytes = wrapper.SerializeAsString();
        const auto sent = m_zmq_socket.send(zmq::buffer(bytes), zmq::send_flags::dontwait);
        NS_ABORT_MSG_IF(!sent, "Failed to send passive IRS update");
        zmq::pollitem_t item = {m_zmq_socket.handle(), 0, ZMQ_POLLIN, 0};
        zmq::poll(&item, 1, std::chrono::seconds(90));
        NS_ABORT_MSG_IF(!(item.revents & ZMQ_POLLIN), "Passive IRS update acknowledgement timed out");
        zmq::message_t response;
        const auto received = m_zmq_socket.recv(response, zmq::recv_flags::dontwait);
        NS_ABORT_MSG_IF(!received || !reply.ParseFromArray(response.data(), response.size()) ||
                            !reply.has_irs_profile_update_ack(),
                        "Passive IRS update outcome is unknown");
    }
    catch (const zmq::error_t& error)
    {
        NS_ABORT_MSG("Passive IRS update transport failed: " << error.what());
    }

    const auto& ack = reply.irs_profile_update_ack();
    if (!ack.error_msg().empty())
    {
        NS_ABORT_MSG_IF(ack.revision() != m_irsRevision, "Passive IRS revisions disagree after rejection");
        throw std::invalid_argument(ack.error_msg());
    }
    NS_ABORT_MSG_IF(ack.revision() != wrapper.irs_profile_update().revision(),
                    "Unexpected passive IRS revision");
    m_irsRevision = ack.revision();
    ++m_irsChannelGeneration;
}

uint64_t
SionnaHelper::GetIrsChannelGeneration() const
{
    return m_irsChannelGeneration;
}

void
SionnaHelper::Start()
{
    std::cout << "ns3sionna configured for mode: " << m_mode << ", submode: " << m_sub_mode << std::endl;

    std::cout << "ns3sionna: trying to connect to sionna via " << m_zmq_url << std::endl;

    // Prepare the information message
    ns3sionna::Wrapper wrapper;

    // Fill the information message
    ns3sionna::SimInitMessage* simulation_info = wrapper.mutable_sim_init_msg();
    simulation_info->set_scene_fname(m_environment);
    simulation_info->set_seed(RngSeedManager::GetSeed());
    simulation_info->set_frequency(m_frequency);
    simulation_info->set_channel_bw(m_channel_bw);
    simulation_info->set_fft_size(m_fft_size);
    simulation_info->set_fixed_coherence_time_ms(m_fixed_coherence_time_ms);
    simulation_info->set_time_evo_model(m_time_evo_model);
    simulation_info->set_subcarrier_spacing(m_subcarrier_spacing);
    simulation_info->set_mode(m_mode);
    simulation_info->set_sub_mode(m_sub_mode);
    if (m_passiveIrs)
    {
        simulation_info->mutable_passive_irs()->CopyFrom(*m_passiveIrs);
    }

    NodeContainer c = NodeContainer::GetGlobal();
    for (auto iter = c.Begin(); iter != c.End(); ++iter)
    {
        Ptr<MobilityModel> mobilityModel = (*iter)->GetObject<MobilityModel>();

        if (mobilityModel)
        {
            // Only send node information if the node has the SionnaMobilityModel
            Ptr<SionnaMobilityModel> sionnaMobilityModel = DynamicCast<SionnaMobilityModel>(mobilityModel);
            NS_ASSERT_MSG(sionnaMobilityModel, "Not using SionnaMobilityModel.");

            ns3sionna::SimInitMessage::NodeInfo* node_info = simulation_info->add_nodes();
            node_info->set_id((*iter)->GetId());

            Vector position = mobilityModel->GetPosition();

            if (sionnaMobilityModel->GetModel() == "Random Walk")
            {
                ns3sionna::SimInitMessage::NodeInfo::RandomWalkModel* random_walk_model = node_info->mutable_random_walk_model();

                ns3sionna::SimInitMessage::NodeInfo::Vector* position_vector = random_walk_model->mutable_position();
                position_vector->set_x(position.x);
                position_vector->set_y(position.y);
                position_vector->set_z(position.z);

                if (sionnaMobilityModel->GetMode() == "Wall")
                {
                    bool wall_value = sionnaMobilityModel->GetModeWall();
                    random_walk_model->set_wall_value(wall_value);
                } else if (sionnaMobilityModel->GetMode() == "Time")
                {
                    int64_t time_value = sionnaMobilityModel->GetModeTime().GetNanoSeconds();
                    NS_ASSERT_MSG(time_value > 0, "Time value must be greater than 0 seconds.");
                    random_walk_model->set_time_value(time_value);
                }
                else
                {
                    double distance_value = sionnaMobilityModel->GetModeDistance();
                    NS_ASSERT_MSG(distance_value > 0.0, "Distance value must be greater than 0 meters.");
                    random_walk_model->set_distance_value(distance_value);
                }

                ns3sionna::SimInitMessage::NodeInfo::RandomWalkModel::RandomVariableStream* speed = random_walk_model->mutable_speed();
                RandomVariableStreamMessage(speed, sionnaMobilityModel->GetSpeed());

                ns3sionna::SimInitMessage::NodeInfo::RandomWalkModel::RandomVariableStream* direction = random_walk_model->mutable_direction();
                RandomVariableStreamMessage(direction, sionnaMobilityModel->GetDirection());
            }
            else
            {
                ns3sionna::SimInitMessage::NodeInfo::ConstantPositionModel* constant_position_model = node_info->mutable_constant_position_model();

                ns3sionna::SimInitMessage::NodeInfo::Vector* position_vector = constant_position_model->mutable_position();
                position_vector->set_x(position.x);
                position_vector->set_y(position.y);
                position_vector->set_z(position.z);
            }
        }
    }
    PopulateMimoConfiguration(*simulation_info);

    // Serialize the information message
    std::string serialized_message;
    wrapper.SerializeToString(&serialized_message);

    // Send the information message
    zmq::message_t zmq_message(serialized_message.data(), serialized_message.size());
    m_zmq_socket.send(zmq_message, zmq::send_flags::none);

    // Receive the reply message
    zmq::message_t zmq_reply;
    zmq::recv_result_t result = m_zmq_socket.recv(zmq_reply, zmq::recv_flags::none);

    NS_ASSERT_MSG(result, "Failed to receive reply after simulation information message.");

    // Check if the reply message is an ack
    ns3sionna::Wrapper reply_wrapper;
    reply_wrapper.ParseFromArray(zmq_reply.data(), zmq_reply.size());

    if (reply_wrapper.has_sim_ack())
    {
        if (reply_wrapper.sim_ack().no_error()) {
            NS_ABORT_MSG_IF(m_passiveIrs && !reply_wrapper.sim_ack().passive_irs_configured(),
                            "Sionna server did not confirm the requested passive IRS");
            NS_ABORT_MSG_IF(m_passiveIrs && m_passiveIrs->has_path_mask() &&
                                !reply_wrapper.sim_ack().passive_irs_paths_configured(),
                            "Sionna server did not confirm the requested IRS path selection");
            if (m_passiveIrs)
            {
                m_activeIrsCells = m_passiveIrs->phase_rad_size();
                m_irsRevision = 0;
                ++m_irsChannelGeneration;
            }
            std::cout << "ns3sionna: connection ... OK" << std::endl;
        } else
        {
            NS_ABORT_MSG("ns3sionna: connection ... FAILED with error: " + reply_wrapper.sim_ack().error_msg());
        }
    } else
    {
        NS_ABORT_MSG("ns3sionna: connection ... FAILED");
    }
}

void
SionnaHelper::Destroy()
{
    RemovePassiveIrsInBandControl();

    // Prepare the request message
    ns3sionna::Wrapper wrapper;
    wrapper.mutable_sim_close_request();

    // Serialize the request message
    std::string serialized_message;
    wrapper.SerializeToString(&serialized_message);

    // Send the request message
    zmq::message_t zmq_message(serialized_message.data(), serialized_message.size());
    m_zmq_socket.send(zmq_message, zmq::send_flags::none);

    // Receive the reply message
    zmq::message_t zmq_reply;
    zmq::recv_result_t result = m_zmq_socket.recv(zmq_reply, zmq::recv_flags::none);

    NS_ASSERT_MSG(result, "Failed to receive reply after close request message.");

    // Check if the reply message is an ack
    ns3sionna::Wrapper reply_wrapper;
    reply_wrapper.ParseFromArray(zmq_reply.data(), zmq_reply.size());

    NS_ASSERT_MSG(reply_wrapper.has_sim_ack(), "Reply after close request is not an ack.");
    if (m_activeIrsCells != 0)
    {
        m_activeIrsCells = 0;
        ++m_irsChannelGeneration;
    }

    // Close socket
    m_zmq_socket.close();
    std::cout << "ns3sionna socket closed" << std::endl;
}

} // namespace ns3
