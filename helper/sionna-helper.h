/*
 * Copyright (c) 2025 Yannik Pilz, A. Zubow
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation;
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 *
 * Author: Yannik Pilz <y.pilz@campus.tu-berlin.de>, A. Zubow <zubow@tkn.tu-berlin.de>
 */

#ifndef SIONNA_HELPER_H
#define SIONNA_HELPER_H

#include "../model/message.pb.h"
#include "sionna-utils.h"
#include "ns3/address.h"
#include "ns3/event-id.h"
#include "ns3/net-device.h"
#include "ns3/nstime.h"
#include "ns3/ptr.h"
#include "ns3/vector.h"
#include <complex>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>
#include <zmq.hpp>

namespace ns3
{

class Node;
class SionnaPropagationCache;

/**
 * This helper is used to configure the ns3sionna framework.
 */
class SionnaHelper
{
public:
    /**
     * Selects the Sionna scene and URL to server.
     * @param environment the relative path to the XML file describing the Sionna scene, e.g. "simple_room/simple_room.xml"
     * @param zmq_url the URL of the Python Sionna server component (local or remote)
     */
    SionnaHelper(std::string environment, std::string zmq_url);
    virtual ~SionnaHelper();

    void RandomVariableStreamMessage(ns3sionna::SimInitMessage::NodeInfo::RandomWalkModel::RandomVariableStream* stream,
                                   Ptr<RandomVariableStream> variable);

    /**
     * Configures the radio parameters of the sionna simulation.
     * @param frequency the center frequency [MHz]
     * @param channel_bw the channel bandwidth (including guard bands) [MHz]
     * @param fft_size the FFT used over the channel_bw
     * @param ofdm_subcarrier_spacing the OFDM subcarrier spacing [Hz]
     * @param fixed_coherence_time_ms the fixed channel coherence time used for caching [ms]
     */
    void Configure(int frequency, int channel_bw, int fft_size, int ofdm_subcarrier_spacing, int fixed_coherence_time_ms); // both in MHz, ms

    /**
     * Configures the radio parameters of the sionna simulation.
     * @param frequency the center frequency [MHz]
     * @param channel_bw the channel bandwidth (including guard bands) [MHz]
     * @param fft_size the FFT used over the channel_bw
     * @param ofdm_subcarrier_spacing the OFDM subcarrier spacing [Hz]
     */
    void Configure(int frequency, int channel_bw, int fft_size, int ofdm_subcarrier_spacing);

    /**
     * Configure the global Sionna transmit PlanarArray.
     *
     * Spacings are measured in wavelengths. If this method is not called, the
     * legacy 1x1 tr38901/V array is used.
     */
    void ConfigureTransmitArray(uint32_t numRows,
                                uint32_t numColumns,
                                double verticalSpacing = 0.5,
                                double horizontalSpacing = 0.5,
                                const std::string& pattern = "tr38901",
                                const std::string& polarization = "V");

    /**
     * Configure the global Sionna receive PlanarArray.
     *
     * Spacings are measured in wavelengths. If this method is not called, the
     * legacy 1x1 dipole/V array is used.
     */
    void ConfigureReceiveArray(uint32_t numRows,
                               uint32_t numColumns,
                               double verticalSpacing = 0.5,
                               double horizontalSpacing = 0.5,
                               const std::string& pattern = "dipole",
                               const std::string& polarization = "V");

    /**
     * Configure one node's Sionna orientation in degrees.
     *
     * Nodes without an explicit orientation retain the legacy server
     * orientation. This method only affects the next Start() message.
     */
    void ConfigureNodeOrientation(uint32_t nodeId,
                                  double azimuthDegrees,
                                  double elevationDegrees,
                                  double rollDegrees);

    /**
     * Configure one static passive IRS for the next Start().
     * Select iso/V arrays at both ends.
     * The front is local +X, rows increase along +Z and columns along +Y.
     * Angles are in degrees. Rotation is Rz(azimuth) Ry(-elevation) Rx(roll).
     * Cell pitches are in meters and phases are in radians, in row-major order.
     * reflectionEfficiency is the reflected power fraction in [0,1].
     */
    void ConfigurePassiveIrs(const Vector& center,
                             double azimuthDegrees,
                             double elevationDegrees,
                             double rollDegrees,
                             uint32_t rows,
                             uint32_t columns,
                             double rowPitchMeters,
                             double columnPitchMeters,
                             const std::vector<double>& phasesRadians,
                             double reflectionEfficiency = 1.0);

    enum PassiveIrsPath : uint32_t
    {
        IRS_DIRECT = 1,
        IRS_WALL_BEFORE = 2,
        IRS_WALL_AFTER = 4,
        IRS_WALL_BOTH_SIDES = 8,
    };

    struct PassiveIrsWall
    {
        Vector centerMeters;
        double azimuthDegrees; // front normal measured from +X around +Z
        double widthMeters;
        double heightMeters;
        std::complex<double> reflection; // copolar field coefficient
    };

    /**
     * Select a nonempty combination of PassiveIrsPath flags for the next Start().
     * Call after ConfigurePassiveIrs(). Walls must coincide with finite vertical
     * surfaces in the RT scene. List each physical surface once.
     */
    void ConfigurePassiveIrsPropagation(uint32_t paths,
                                        const std::vector<PassiveIrsWall>& walls = {});

    /**
     * Apply a complete row-major phase profile at Simulator::Now().
     * Call from the ns-3 simulation thread after Start(). The call returns
     * only after the server confirms the new revision. Invalid profiles and
     * explicit server rejections throw without changing the active revision.
     */
    void UpdatePassiveIrsProfile(const std::vector<double>& phasesRadians);

    /**
     * Focus the panel for illumination from transmitter. Sionna evaluates
     * node positions at Simulator::Now() and holds the resulting profile
     * until the next IRS update. The optional common offset is in radians.
     */
    void FocusPassiveIrs(Ptr<const Node> transmitter,
                         Ptr<const Node> receiver,
                         double phaseOffsetRadians = 0.0);
    void FocusPassiveIrs(Ptr<const Node> transmitter,
                         const Vector& targetPointMeters,
                         double phaseOffsetRadians = 0.0);

    /** Experimental local EtherType carrying an explicit IRS phase profile. */
    static constexpr uint16_t IRS_CONTROL_PROTOCOL = 0x88b5;

    /**
     * Listen on one controller device after Start(). A valid, successfully received
     * profile becomes active delay after reception. Delay is fixed for this installation.
     * The channel switches atomically, and profiles with the same deadline apply in
     * reception order. Destroy() cancels pending profiles and detaches the listener.
     */
    void InstallPassiveIrsInBandControl(Ptr<NetDevice> receiver, Time delay);

    /**
     * Send a unicast control frame over the supplied device. The result indicates
     * whether the device accepted the packet, as in NetDevice::Send.
     * The receiver checks the number of cells against its active panel.
     */
    static bool SendPassiveIrsProfile(Ptr<NetDevice> sender,
                                      const Address& destination,
                                      const std::vector<double>& phasesRadians);

    /** Generation used by propagation caches to invalidate their snapshots. */
    uint64_t GetIrsChannelGeneration() const;

    /** Remove all explicit node-orientation overrides. */
    void ClearNodeOrientations();

    // ID range for passive objects: clearly separated from radio node IDs
    // (enforced by the helper and the server).
    const static uint32_t PASSIVE_OBJECT_ID_MIN = 1000000;

    /**
     * A radio node rigidly attached to a passive scatterer object (e.g. a
     * smartphone held by the walking person). The server co-moves the node
     * with the passive object: before every CSI request it places the node at
     * parent_pos + R_z(heading)*offset, overriding the node's own mobility.
     */
    struct SionnaPassiveAttachment
    {
        uint32_t nodeId{0};                         ///< radio node id (must exist in the scenario)
        Vector offset{0.0, 0.0, 0.0};               ///< offset in the passive object's local frame [m]
        bool followHeading{true};                   ///< rotate offset with the travel heading (body-mounted)
    };

    /**
     * Description of a passive (non-radio) scatterer object, e.g. a clothed
     * person. Passive objects only reflect/scatter/absorb rays; they never
     * become TX or RX nodes.
     */
    struct SionnaPassiveObject
    {
        uint32_t id{0};                              ///< >= PASSIVE_OBJECT_ID_MIN
        std::string meshFile;                        ///< OBJ mesh file (Blender export), relative to the scene folder; empty when animationManifest is set
        std::string animationManifest;               ///< walk-animation manifest (JSON) path; empty -> static meshFile. Exactly one of the two must be set.
        std::string material;                        ///< radio material name; empty -> server default "human_body"
        std::vector<std::pair<Vector, double>> waypoints; ///< path: position + pause [s] upon arrival; first entry = start
        double speed{1.2};                          ///< constant travel speed [m/s], must be > 0
        bool alignToHeading{true};                  ///< rotate mesh to face travel direction (forward axis = +x)
        bool hasOrientation{false};                 ///< use an explicit orientation instead of heading-following (not supported with animations)
        double azimuthDegrees{0.0};
        double elevationDegrees{0.0};
        double rollDegrees{0.0};
        std::vector<SionnaPassiveAttachment> attachments; ///< radio nodes co-moving with this object
    };

    /**
     * Register a passive scatterer object. Must be called before Start().
     *
     * Mobility is simulated server-side from the waypoint path (Option A):
     * the object starts at waypoints[0] at t=0, travels at constant `speed`
     * and pauses at each waypoint; after the last waypoint it stays put.
     * Waypoint positions refer to the mesh's axis-aligned bounding-box
     * center. The server writes a ground-truth CSV (time, ID, position,
     * velocity) for every configured passive object.
     *
     * Throws std::invalid_argument on invalid configuration (ID range,
     * duplicates, meshFile/animationManifest XOR violation, non-positive
     * speed, empty path, explicit orientation with an animation).
     */
    void AddPassiveObject(const SionnaPassiveObject& object);
    /**
     * Populate array and explicit node-orientation fields in an IPC message.
     *
     * Existing node entries are matched by ns-3 node ID.
     */
    void PopulateMimoConfiguration(ns3sionna::SimInitMessage& simulationInfo) const;

    /** Reserve two consecutive nonnegative RNG stream IDs (RT, mobility).
     * Callers must allocate other ns-3 objects outside this reserved range.
     * The mapping snapshots RngSeedManager seed/run when the message is built.
     */
    int64_t AssignStreams(int64_t stream);
    void PopulateRandomness(ns3sionna::SimInitMessage& simulationInfo) const;

    /**
     * Connect ns3 to Sionna.
     */
    void Start();

    /**
     * Teardown and cleanup
     */
    void Destroy();

    /**
     * Set the mode
     * @param mode MODE_P2P, MODE_P2MP or MODE_P2MP_LAH
     */
    void SetMode(int mode);

    /**
     * Set the submode
     * @param sub_mode the number of computed look-ahead CSI values
     */
    void SetSubMode(int sub_mode);

    double GetNoiseFloor();
    int GetFrequency();

private:
    struct AntennaArrayConfiguration
    {
        bool configured{false};
        uint32_t numRows{1};
        uint32_t numColumns{1};
        double verticalSpacing{0.5};
        double horizontalSpacing{0.5};
        std::string pattern;
        std::string polarization;
    };

    struct NodeOrientation
    {
        double azimuthDegrees{0.0};
        double elevationDegrees{0.0};
        double rollDegrees{0.0};
    };

    static void ConfigureArray(AntennaArrayConfiguration& config,
                               uint32_t numRows,
                               uint32_t numColumns,
                               double verticalSpacing,
                               double horizontalSpacing,
                               const std::string& pattern,
                               const std::string& polarization);

    void SendIrsProfileUpdate(ns3sionna::IrsProfileUpdate update);
    // A channel lookup at the deadline must see the update even if its event was
    // enqueued before the activation event.
    friend class SionnaPropagationCache;
    void ApplyDueIrsProfiles();
    void RemovePassiveIrsInBandControl();
    void ReceivePassiveIrsProfile(Ptr<NetDevice> device,
                                  Ptr<const Packet> packet,
                                  uint16_t protocol,
                                  const Address& source,
                                  const Address& destination,
                                  NetDevice::PacketType packetType);

    void SetFrequency(int frequency); // in MHz
    void SetChannelBandwidth(int channel_bw); // in MHz
    void SetFFTSize(int fft_size);
    void SetSubcarrierSpacing(int subcarrier_spacing);

private:
    std::string m_zmq_url; // URL of sionna server component
    std::string m_environment; // relative location of XML scenario fi
    int m_mode; // 1=P2P, 2=P2MP, 3=P2MP=LAH
    int m_sub_mode; // used by mode 3
    zmq::context_t m_zmq_context;
    int m_frequency; // in MHz
    int m_channel_bw; // in Mhz
    int m_fixed_coherence_time_ms; // ms
    int m_fft_size;
    int m_subcarrier_spacing; // in Hz
    double m_noiseDbm;
    AntennaArrayConfiguration m_txArray;
    AntennaArrayConfiguration m_rxArray;
    std::map<uint32_t, NodeOrientation> m_nodeOrientations;
    std::vector<SionnaPassiveObject> m_passiveObjects;
    std::optional<ns3sionna::PassiveIrsConfig> m_passiveIrs;
    uint32_t m_activeIrsCells{0};
    uint64_t m_irsRevision{0};
    uint64_t m_irsChannelGeneration{0};
    struct PendingIrsProfile
    {
        Time activation;
        ns3sionna::IrsProfileUpdate update;
    };
    Ptr<Node> m_irsControlNode;
    Time m_irsReconfigurationDelay;
    EventId m_irsActivationEvent;
    std::deque<PendingIrsProfile> m_pendingIrsProfiles;
    uint64_t m_rtStream{0};
    uint64_t m_mobilityStream{1};
    std::string m_time_evo_model; // position or doppler based

public:
    zmq::socket_t m_zmq_socket; // ZMQ socket used for connecting ns3 with Sionna

    // possible modes of operation
    const static int MODE_P2P = 1; // only CSI for a single P2P is computed within a single Sionna call
    const static int MODE_P2MP = 2; // a full CSI P2MP (TX to all other RX nodes) is computed within a single Sionna call
    const static int MODE_P2MP_LAH = 3; // same as mode 2 but in addition also future not yet needed channels are computed

    // submode operations
    const static int SUB_MODE_IGNORED = -1;

    // default value used by ns spectrummodel
    const static int GUARD_MULTIPLIER = 3;
};
} // namespace ns3

#endif // SIONNA_HELPER_H
