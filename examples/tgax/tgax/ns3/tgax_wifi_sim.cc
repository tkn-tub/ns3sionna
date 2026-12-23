/*
 * tgax_wifi_sim.cc -- Stage 5: configurable 802.11ax WiFi simulation on
 * ray-traced channels (ns-3.40 + sionna contrib + ns3sionna-research server).
 *
 * One binary covers every Stage-5 smoke scenario:
 *   - 1 AP + N STAs (N >= 1), SISO (1x1) or SU beamforming (MRT, --apAntennas
 *     TX antennas, --staAntennas RX antennas, 1 stream),
 *   - multiple BSSs (one AP per --apPositions entry; each STA is served by the
 *     AP given by --staBss) for the two-BSS fairness test,
 *   - fixed (ConstantRate, HeMcs) or Minstrel rate adaptation.
 *
 * The channel is computed by an external Sionna RT server
 * (contrib/sionna/model/ns3sionna/ns3sionna_server.py) reached over ZeroMQ.
 * `scene` must be an ABSOLUTE path: the server resolves the scene as
 * os.path.join(model_folder, scene_fname) and os.path.join drops the prefix
 * for absolute paths (verified against ns3sionna_server.py during the Stage-5
 * rule-1 investigation); Mitsuba then resolves meshes/ relative to the XML.
 *
 * Outputs (written into --outputDir, created if missing):
 *   kpi.csv                per-STA aggregate KPIs, one row per STA
 *   phy_rx.csv             one row per data-frame PHY reception (OK/ERROR/DROP)
 *   throughput_series.csv  per-STA throughput samples every --reportIntervalMs
 *   meta.csv               key,value echo of the full configuration + noise floor
 *
 * SNR columns (OPEN_QUESTIONS 2026-12-19, option A): ns-3.40 traces
 * PhyRxOk/RxError with the WIDEBAND scalar SNR (InterferenceHelper::
 * CalculateSnr = total in-band power / noise+interference). That scalar is the
 * frequency-selective effective SINR for MRT (the fork's spectrum model
 * compresses per-subcarrier SINR and flat-rescales the PSD) but only the
 * arithmetic wideband mean for SISO -- the two are NOT comparable
 * (D-stage5-2). phy_rx.csv therefore ALSO carries effective_snr_db, the
 * frequency-selective effective SINR of BOTH modes, exported from the fork's
 * own machinery: per-STA HeBerErrorRateModel "MappingApplied" (SISO 1x1 HE SU,
 * mean-uncoded-BER mapping over the HE data tones) and the spectrum model's
 * "MimoRx" trace (MRT). kpi.csv carries the per-STA mean (mean_effective_snr_db).
 *
 * Noise floor (meta.csv) follows the authoritative ns-3 link budget used by
 * the spectrum loss model (contrib/sionna/model/wifi-link-budget.cc):
 *   P_noise = k * T * B * 10^(NF/10),  k = 1.3803e-23 J/K, T = 290.0 K,
 *   B = PPDU channel width in Hz, NF = --noiseFigureDb in dB.
 *
 * Code patterns (rule 1: read, do not guess):
 *   KPI/trace contract   ns3sionna-research/examples/performance-sionna-tcp.cc
 *   MIMO/beamforming     ns3sionna-research/examples/example-su-beamforming-sionna.cc
 *   helper APIs          contrib/sionna/helper/sionna-{helper,mimo-helper}.{h,cc}
 */

#include <cmath>
#include <complex>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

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

#include "ns3/cfr-tag.h"
#include "ns3/error-rate-model.h"
#include "ns3/he-ber-error-rate-model.h"
#include "ns3/nist-error-rate-model.h"
#include "ns3/spectrum-wifi-phy.h"
#include "ns3/wifi-mac-header.h"
#include "ns3/wifi-net-device.h"
#include "ns3/wifi-phy.h"
#include "ns3/wifi-tx-vector.h"
#include "ns3/tcp-cubic.h"

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("TgaxWifiSim");

namespace
{

// ---------------------------------------------------------------------------
// CLI state
// ---------------------------------------------------------------------------
std::string g_scene;
std::string g_serverUrl = "tcp://localhost:5555";
std::string g_apPositions;
std::string g_staPositions;
std::string g_staBss;
bool g_perBssSsid = false;
bool g_dualPolarization = false;
bool g_rtsCts = false;
uint32_t g_apAntennas = 1;
uint32_t g_staAntennas = 1;
std::string g_mimoMode = "siso"; // siso | beamforming | spatial-multiplexing
uint32_t g_channel = 42;
uint32_t g_channelWidth = 80;
double g_txPowerDbm = 30.0;
double g_noiseFigureDb = 7.0;
int g_seed = 1;
double g_runS = 6.0;
double g_trafficStartS = 1.0;
double g_dataRateMbps = 600.0;
std::string g_rateAdaptation = "fixed"; // fixed | minstrel
uint32_t g_mcs = 3;
int g_mode = 2;     // Sionna server MODE_P2MP
int g_subMode = 16; // unused for mode 2; fork examples pass 16
bool g_caching = true;
std::string g_outputDir = "results/stage5/run";
uint32_t g_reportIntervalMs = 100;
bool g_verbose = false;

// ---------------------------------------------------------------------------
// Simulation state
// ---------------------------------------------------------------------------
Ptr<SionnaPropagationCache> g_cache;
Ptr<SionnaSpectrumPropagationLossModel> g_spectrumModel;
Ptr<Node> g_beamApNode, g_beamStaNode; // only for beamforming MRT snapshots
std::vector<Ptr<PacketSink>> g_sinks;
std::ofstream g_phyRxOut;
std::ofstream g_apTxNssOut;
std::ofstream g_throughputSeries;
Time g_lastReport{0};

struct StaKpi
{
    uint32_t index = 0;
    uint32_t nodeId = 0;
    uint32_t bss = 0;
    uint32_t apNodeId = 0;
    Vector pos{0, 0, 0};
    Ptr<PacketSink> sink;
    uint64_t bytesBaseline = 0;   // sink total at traffic start (fixed)
    uint64_t lastReportBytes = 0; // sink total at the last throughput report
    uint64_t rxOk = 0;
    uint64_t rxError = 0;
    uint64_t rxDrop = 0;
    uint64_t rxPhyBytes = 0; // sum of packet sizes of OK data receptions
    double snrSumDb = 0;
    uint64_t snrCount = 0;
    double effSnrSumDb = 0; // frequency-selective effective SINR (option A)
    uint64_t effSnrCount = 0;
    double pathLossSumDb = 0;
    uint64_t pathLossCount = 0;
    double rxPowerSumDbm = 0;
    uint64_t rxPowerCount = 0;
};
std::vector<StaKpi> g_stas;

// PHY reception latch (performance-sionna-tcp.cc pattern).
struct PhyRxBeginSample
{
    double timeSeconds = 0;
    Vector pos{0, 0, 0};
    bool hasCfrTag = false;
    double pathLossDb = std::numeric_limits<double>::quiet_NaN();
    double rxPowerDbm = std::numeric_limits<double>::quiet_NaN();
};
std::map<std::pair<uint32_t, uint64_t>, PhyRxBeginSample> g_phyRxBeginSamples;
std::set<std::pair<uint32_t, uint64_t>> g_phyRxFinalized;

// ---------------------------------------------------------------------------
// Effective-SINR diagnostics (OPEN_QUESTIONS 2026-12-19, option A; human OK
// 2026-12-19). ns-3.40 traces PhyRxOk/RxError with the WIDEBAND scalar SNR
// (InterferenceHelper::CalculateSnr, interference-helper.cc:408-430): for MRT
// that scalar ~= the effective SINR (the fork's spectrum model compresses the
// frequency-selective SINR and flat-rescales the PSD, sionna-spectrum-
// propagation-loss-model.cc:1210-1256), for SISO it stays the arithmetic
// wideband mean and is not comparable (D-stage5-2). We export the effective
// SINR of BOTH modes from the fork's own machinery:
//   SISO 1x1 HE SU: a per-STA HeBerErrorRateModel wrapper, pre-installed on
//     each STA PHY (the spectrum model would create one lazily at
//     sionna-spectrum-propagation-loss-model.cc:1262-1285 for the identical
//     mean-uncoded-BER PER path; pre-installing keeps that path and lets the
//     "MappingApplied" trace be connected). Installed ONLY in SISO mode: in
//     MRT the spectrum model already compressed the SINR, so a second
//     MeanUncodedBer pass in the wrapper would double-compress.
//   MRT: the spectrum model's "MimoRx" trace (per MIMO PSDU: ppdu uid, tx
//     node, rx node, effective SINR, PER, rank).
// Correlation to phy_rx rows is by per-STA sequence (the PPDU uid is a
// separate counter from packet uids, phy-entity.cc:1293-1296, so uids cannot
// be joined): every fire advances the STA's latch seq; a finalized row
// consumes the latch iff seq advanced since that STA's previous finalize.
// OK/ERROR rows always have a fresh fire (the payload was decoded); DROP rows
// without payload decode report NaN.
// ---------------------------------------------------------------------------
struct EffectiveSnrLatch
{
    uint64_t seq = 0;
    double effectiveSinrDb = std::numeric_limits<double>::quiet_NaN();
    uint64_t ppduUid = 0;
};
std::map<uint32_t, EffectiveSnrLatch> g_effSnrLatch;  // by STA node id
std::map<uint32_t, uint64_t> g_effSnrConsumedSeq;     // last seq consumed per STA
uint64_t g_effSnrSisoFires = 0;   // MappingApplied callback invocations
uint64_t g_effSnrMimoFires = 0;   // MimoRx callback invocations (STA receivers)
uint64_t g_effSnrRowsWith = 0;    // phy_rx rows written with an effective SINR
uint64_t g_effSnrRowsWithout = 0; // phy_rx rows without (no fresh fire, e.g. DROP)
// Per-STA last-latched path loss, updated at every PhyRxBegin. An A-MPDU PSDU's
// top-level packet carries no CFRTag (its subframe tags are lost by
// MpduAggregator::Aggregate) and its UID differs from its MPDUs', so the UID
// latch above cannot be looked up at finalize time; all MPDUs of one PPDU share
// the same wideband loss and PhyRxBegin fires before RxOk/RxDrop, so this last
// value is the current PPDU's.
struct LastPhyRxPathloss
{
    bool valid = false;
    double pathLossDb = std::numeric_limits<double>::quiet_NaN();
    double rxPowerDbm = std::numeric_limits<double>::quiet_NaN();
    double timeSeconds = 0;
    Vector pos{0, 0, 0};
};
std::map<uint32_t, LastPhyRxPathloss> g_lastPhyRxPathloss;
std::set<uint32_t> g_staNodeIds;
std::map<std::string, uint32_t> g_macNodeIds;
static constexpr uint32_t INVALID_NODE_ID = 0xFFFFFFFF;

// Trace diagnostic counters (written to diagnostics.csv after the run).
struct PhyRxDiag
{
    uint64_t rxOkFired = 0;   // State/RxOk callback invocations (all nodes)
    uint64_t rxErrorFired = 0;
    uint64_t rxDropFired = 0;
    uint64_t beginFired = 0;  // PhyRxBegin callback invocations (all nodes)
    uint64_t beginStored = 0;
    uint64_t finalizeCalls = 0;
    uint64_t finalizeSkippedNodeFilter = 0;
    uint64_t finalizeSkippedDedup = 0;
    uint64_t rowsWritten = 0;
    // WritePhyRxRow early-return reasons:
    uint64_t rejectNotDataFrame = 0;
    uint64_t rejectNoSta = 0;
    // Path-loss source for written rows:
    uint64_t pathlossFromPacketTag = 0; // CFRTag on the received (single-MPDU) packet
    uint64_t pathlossFromBeginLatch = 0; // PhyRxBegin latch (A-MPDU fallback)
    uint64_t pathlossUnavailable = 0;
};
PhyRxDiag g_diag;

// Hex dump of the first few packets rejected inside WritePhyRxRow (debug).
struct RejectedSample
{
    std::string reason;
    uint64_t uid = 0;
    uint32_t size = 0;
    std::string hex; // first 16 bytes
};
std::vector<RejectedSample> g_rejectedSamples;
constexpr size_t MAX_REJECTED_SAMPLES = 8;

// Noise floor: same formula and constants as contrib/sionna/model/
// wifi-link-budget.cc (WifiLinkBudget::Calculate) and its call site in
// sionna-spectrum-propagation-loss-model.cc (T = WIFI_NOISE_TEMPERATURE_K).
constexpr double BOLTZMANN_J_PER_K = 1.3803e-23;
constexpr double WIFI_NOISE_TEMPERATURE_K = 290.0;

double
ComputeNoiseFloorDbm(double widthMhz, double noiseFigureDb)
{
    const double bwHz = widthMhz * 1e6;
    const double noiseW =
        BOLTZMANN_J_PER_K * WIFI_NOISE_TEMPERATURE_K * bwHz *
        std::pow(10.0, noiseFigureDb / 10.0);
    return 10.0 * std::log10(noiseW / 1e-3);
}

double
LinearSnrToDb(double snrLinear)
{
    return snrLinear > 0.0 ? 10.0 * std::log10(snrLinear)
                           : std::numeric_limits<double>::quiet_NaN();
}

// ---------------------------------------------------------------------------
// Small helpers (fork example patterns)
// ---------------------------------------------------------------------------
Vector
ParsePosition(const std::string& text)
{
    Vector v;
    char comma1 = 0, comma2 = 0;
    std::istringstream in(text);
    if (!(in >> v.x >> comma1 >> v.y >> comma2 >> v.z) || comma1 != ',' || comma2 != ',')
    {
        NS_FATAL_ERROR("position must be x,y,z: " << text);
    }
    return v;
}

std::vector<Vector>
ParsePositions(const std::string& text)
{
    std::vector<Vector> out;
    std::istringstream in(text);
    std::string item;
    while (std::getline(in, item, ';'))
    {
        if (!item.empty())
        {
            out.push_back(ParsePosition(item));
        }
    }
    NS_ABORT_MSG_IF(out.empty(), "no positions parsed from '" << text << "'");
    return out;
}

std::vector<uint32_t>
ParseBssList(const std::string& text, size_t expected)
{
    std::vector<uint32_t> out;
    std::istringstream in(text);
    std::string item;
    while (std::getline(in, item, ';'))
    {
        if (!item.empty())
        {
            out.push_back(static_cast<uint32_t>(std::stoul(item)));
        }
    }
    NS_ABORT_MSG_IF(out.size() != expected,
                      "staBss has " << out.size() << " entries, expected " << expected);
    return out;
}

bool
IsStaNode(uint32_t nodeId)
{
    return g_staNodeIds.find(nodeId) != g_staNodeIds.end();
}

StaKpi*
FindSta(uint32_t nodeId)
{
    for (auto& sta : g_stas)
    {
        if (sta.nodeId == nodeId)
        {
            return &sta;
        }
    }
    return nullptr;
}

Vector
GetNodePosition(uint32_t nodeId)
{
    Ptr<Node> node = NodeList::GetNode(nodeId);
    Ptr<MobilityModel> mob = node ? node->GetObject<MobilityModel>() : nullptr;
    return mob ? mob->GetPosition() : Vector(0, 0, 0);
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

// Unwrap one A-MPDU subframe (identity if the packet is a plain MPDU).
Ptr<const Packet>
FirstDataFrame(Ptr<const Packet> packet)
{
    AmpduSubframeHeader delimiter;
    if (packet->PeekHeader(delimiter) && delimiter.IsSignatureValid() &&
        delimiter.GetLength() >= 24 && packet->GetSize() >= 4u + delimiter.GetLength())
    {
        return packet->CreateFragment(4, delimiter.GetLength());
    }
    return packet;
}

// A-MPDU-aware data-frame check (example-su-beamforming-sionna.cc pattern).
bool
IsDataFrame(Ptr<const Packet> packet)
{
    if (!packet)
    {
        return false;
    }
    const Ptr<const Packet> mpdu = FirstDataFrame(packet);
    WifiMacHeader header;
    return mpdu->GetSize() >= 24 && mpdu->PeekHeader(header) > 0 && header.IsData();
}

// ---------------------------------------------------------------------------
// MRT beamforming: precode each HE-SU PPDU with the current ray-traced
// channel to the (single) station -- example-su-beamforming-sionna.cc.
// ---------------------------------------------------------------------------
void
RecordApTxNss(uint32_t nodeId, WifiConstPsduMap psdus, WifiTxVector tx, double)
{
    if (!psdus.empty() && tx.GetPreambleType() == WIFI_PREAMBLE_HE_SU)
    {
        g_apTxNssOut << Simulator::Now().GetSeconds() << ',' << nodeId << ','
                     << static_cast<unsigned>(tx.GetNss()) << '\n';
    }
}

void
InstallMrt(WifiConstPsduMap psdus, WifiTxVector tx, double)
{
    if (tx.GetPreambleType() != WIFI_PREAMBLE_HE_SU || psdus.empty())
    {
        return; // non-HE frames (beacons, ...) are sent without precoding
    }
    const auto ap = g_beamApNode->GetObject<MobilityModel>();
    const auto sta = g_beamStaNode->GetObject<MobilityModel>();
    const auto channel = g_cache->GetPropagationChannelMatrix(ap, sta);
    const auto now = Simulator::Now();
    MultiUserChannelSnapshot snapshot{now, MultiUserChannelDirection::DOWNLINK, {}};
    snapshot.users.push_back({1,
                              g_beamApNode->GetId(),
                              g_beamStaNode->GetId(),
                              MultiUserChannelDirection::DOWNLINK,
                              now,
                              {1, g_staAntennas, 0.5, 0.5, "iso", "V"},
                              g_cache->GetPropagationFreq(ap, sta),
                              g_cache->GetPropagationLoss(ap, sta),
                              channel});
    g_spectrumModel->SetDownlinkTransmissionSnapshot(snapshot);
    g_spectrumModel->SetPrecodingMatrix(MimoPrecodingMatrix::MaximumRatioTransmission(channel));
}

// ---------------------------------------------------------------------------
// PHY reception logging (performance-sionna-tcp.cc latch/finalize pattern).
// The row is latched at PhyRxBegin and written once the outcome is known, so
// failed decodes are logged too. Rows are only written for data frames
// (A-MPDU aware check at finalize time).
// ---------------------------------------------------------------------------
void
WritePhyRxRow(uint32_t rxNodeId,
              const PhyRxBeginSample* beginSample,
              Ptr<const Packet> packet,
              const std::string& rxStatus,
              double snrDb)
{
    auto recordReject = [](const char* reason, uint64_t uid, uint32_t size,
                           const Ptr<const Packet>& pkt) {
        if (g_rejectedSamples.size() < MAX_REJECTED_SAMPLES)
        {
            RejectedSample s;
            s.reason = reason;
            s.uid = uid;
            s.size = size;
            std::ostringstream hex;
            hex << std::hex;
            const uint32_t n = std::min<uint32_t>(16, size);
            std::vector<uint8_t> buf(n, 0);
            pkt->CopyData(buf.data(), n);
            for (uint32_t i = 0; i < n; ++i)
            {
                hex.width(2);
                hex.fill('0');
                hex << static_cast<int>(buf[i]);
            }
            s.hex = hex.str();
            g_rejectedSamples.push_back(s);
        }
    };
    if (!IsDataFrame(packet))
    {
        ++g_diag.rejectNotDataFrame;
        recordReject("not_data_frame", packet->GetUid(), packet->GetSize(), packet);
        return;
    }
    StaKpi* sta = FindSta(rxNodeId);
    if (sta == nullptr)
    {
        ++g_diag.rejectNoSta;
        return;
    }

    // Path loss + received power. The CFRTag is attached per-MPDU by the
    // transmit-side spectrum model (sionna-spectrum-propagation-loss-model.cc).
    // A single-MPDU PSDU keeps the tag (WifiPsdu::GetPacket copies the MPDU,
    // and Packet::Copy preserves packet tags), so it is read straight off the
    // received packet. An A-MPDU PSDU's top-level packet does NOT carry the
    // per-subframe tags (MpduAggregator::Aggregate concatenates bytes only),
    // so the PhyRxBegin latch is the fallback there: all MPDUs of one PPDU
    // share the same wideband loss and PhyRxBegin (per MPDU) fires before
    // RxOk/RxDrop (per PSDU), so the latched value is the current PPDU's.
    double pathLossDb = std::numeric_limits<double>::quiet_NaN();
    double rxPowerDbm = std::numeric_limits<double>::quiet_NaN();
    CFRTag tag;
    const auto lastIt = g_lastPhyRxPathloss.find(rxNodeId);
    const LastPhyRxPathloss* last =
        (lastIt != g_lastPhyRxPathloss.end() && lastIt->second.valid) ? &lastIt->second : nullptr;
    if (packet->PeekPacketTag(tag) && std::isfinite(tag.GetPathloss()))
    {
        pathLossDb = tag.GetPathloss();
        rxPowerDbm = g_txPowerDbm - pathLossDb;
        ++g_diag.pathlossFromPacketTag;
    }
    else if (last != nullptr)
    {
        pathLossDb = last->pathLossDb;
        rxPowerDbm = last->rxPowerDbm;
        ++g_diag.pathlossFromBeginLatch;
    }
    else
    {
        ++g_diag.pathlossUnavailable;
    }

    const double timeSeconds = beginSample != nullptr
                                   ? beginSample->timeSeconds
                                   : (last != nullptr ? last->timeSeconds
                                                      : Simulator::Now().GetSeconds());
    const Vector pos = beginSample != nullptr
                           ? beginSample->pos
                           : (last != nullptr ? last->pos : GetNodePosition(rxNodeId));

    // TX node via the MAC header of the (sub)frame.
    uint32_t txNodeId = INVALID_NODE_ID;
    WifiMacHeader hdr;
    if (FirstDataFrame(packet)->PeekHeader(hdr) > 0)
    {
        txNodeId = LookupNodeIdForMac(hdr.GetAddr2());
    }

    // Fallback SNR from the path loss when the trace provides none (RxDrop);
    // same idea as the fork example's FallbackSnrFromPathLoss.
    if (!std::isfinite(snrDb) && std::isfinite(rxPowerDbm))
    {
        const double noiseFloorDbm = ComputeNoiseFloorDbm(g_channelWidth, g_noiseFigureDb);
        snrDb = rxPowerDbm - noiseFloorDbm;
    }

    // Effective SINR (option A): consume the per-STA latch iff it advanced
    // since this STA's previous finalize (see g_effSnrLatch declaration).
    // Placed after the data-frame/STA rejection checks so consumption stays
    // aligned with WRITTEN rows only. DROP rows report NaN (no payload was
    // decoded) but still advance the consumed sequence: the MRT "MimoRx" fire
    // happens at PSD computation, i.e. even for frames the PHY later drops,
    // so the sequence must stay aligned for the NEXT row of this STA.
    double effectiveSnrDb = std::numeric_limits<double>::quiet_NaN();
    const auto latchIt = g_effSnrLatch.find(rxNodeId);
    if (latchIt != g_effSnrLatch.end())
    {
        const auto consumedIt = g_effSnrConsumedSeq.find(rxNodeId);
        const uint64_t lastConsumed =
            consumedIt != g_effSnrConsumedSeq.end() ? consumedIt->second : 0;
        if (rxStatus == "DROP")
        {
            g_effSnrConsumedSeq[rxNodeId] = latchIt->second.seq;
            ++g_effSnrRowsWithout;
        }
        else if (latchIt->second.seq > lastConsumed)
        {
            effectiveSnrDb = latchIt->second.effectiveSinrDb;
            g_effSnrConsumedSeq[rxNodeId] = latchIt->second.seq;
            ++g_effSnrRowsWith;
        }
        else
        {
            ++g_effSnrRowsWithout; // stale latch: no fresh fire for this frame
        }
    }

    g_phyRxOut << std::setprecision(12) << timeSeconds << ',' << rxNodeId << ',' << pos.x << ','
               << pos.y << ',' << pos.z << ',' << txNodeId << ',' << pathLossDb << ','
               << rxPowerDbm << ',' << snrDb << ',' << rxStatus << ',' << packet->GetUid() << ','
               << packet->GetSize() << ',' << effectiveSnrDb << '\n';

    // Per-STA KPI accumulation.
    if (rxStatus == "OK")
    {
        sta->rxOk++;
        sta->rxPhyBytes += packet->GetSize();
    }
    else if (rxStatus == "ERROR")
    {
        sta->rxError++;
    }
    else
    {
        sta->rxDrop++;
    }
    if (std::isfinite(snrDb))
    {
        sta->snrSumDb += snrDb;
        sta->snrCount++;
    }
    if (std::isfinite(effectiveSnrDb))
    {
        sta->effSnrSumDb += effectiveSnrDb;
        sta->effSnrCount++;
    }
    if (std::isfinite(pathLossDb))
    {
        sta->pathLossSumDb += pathLossDb;
        sta->pathLossCount++;
    }
    if (std::isfinite(rxPowerDbm))
    {
        sta->rxPowerSumDbm += rxPowerDbm;
        sta->rxPowerCount++;
    }
}

void
PhyRxBeginTrace(std::string context,
                Ptr<const Packet> packet,
                std::map<WifiSpectrumBandInfo, double> rxPowerWPerBand)
{
    (void) rxPowerWPerBand;
    ++g_diag.beginFired;
    const uint32_t rxNodeId = ExtractNodeIdFromContext(context);
    if (rxNodeId == INVALID_NODE_ID || !IsStaNode(rxNodeId) || !packet)
    {
        return;
    }
    PhyRxBeginSample sample{};
    sample.timeSeconds = Simulator::Now().GetSeconds();
    sample.pos = GetNodePosition(rxNodeId);
    CFRTag tag;
    sample.hasCfrTag = packet->PeekPacketTag(tag);
    if (sample.hasCfrTag)
    {
        sample.pathLossDb = tag.GetPathloss();
        sample.rxPowerDbm = g_txPowerDbm - sample.pathLossDb;
        // Maintain the per-STA last-latched path loss (A-MPDU fallback at
        // finalize time; see g_lastPhyRxPathloss declaration).
        LastPhyRxPathloss& last = g_lastPhyRxPathloss[rxNodeId];
        last.valid = true;
        last.pathLossDb = sample.pathLossDb;
        last.rxPowerDbm = sample.rxPowerDbm;
        last.timeSeconds = sample.timeSeconds;
        last.pos = sample.pos;
    }
    g_phyRxBeginSamples[{rxNodeId, packet->GetUid()}] = sample;
    ++g_diag.beginStored;
}

void
FinalizePhyRx(std::string context,
              Ptr<const Packet> packet,
              const std::string& rxStatus,
              double snrLinear)
{
    ++g_diag.finalizeCalls;
    const uint32_t rxNodeId = ExtractNodeIdFromContext(context);
    if (rxNodeId == INVALID_NODE_ID || !IsStaNode(rxNodeId) || !packet)
    {
        ++g_diag.finalizeSkippedNodeFilter;
        return;
    }
    const auto key = std::make_pair(rxNodeId, packet->GetUid());
    if (g_phyRxFinalized.find(key) != g_phyRxFinalized.end())
    {
        ++g_diag.finalizeSkippedDedup;
        return;
    }
    auto it = g_phyRxBeginSamples.find(key);
    WritePhyRxRow(rxNodeId,
                  it != g_phyRxBeginSamples.end() ? &it->second : nullptr,
                  packet,
                  rxStatus,
                  LinearSnrToDb(snrLinear));
    ++g_diag.rowsWritten;
    g_phyRxFinalized.insert(key);
    if (it != g_phyRxBeginSamples.end())
    {
        g_phyRxBeginSamples.erase(it);
    }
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
    ++g_diag.rxOkFired;
    FinalizePhyRx(context, packet, "OK", snrLinear);
}

void
PhyRxErrorTrace(std::string context, Ptr<const Packet> packet, double snrLinear)
{
    ++g_diag.rxErrorFired;
    FinalizePhyRx(context, packet, "ERROR", snrLinear);
}

void
PhyRxDropTrace(std::string context, Ptr<const Packet> packet, WifiPhyRxfailureReason reason)
{
    (void) reason;
    ++g_diag.rxDropFired;
    FinalizePhyRx(context, packet, "DROP", std::numeric_limits<double>::quiet_NaN());
}

// ---------------------------------------------------------------------------
// Effective-SINR trace sinks (option A; see g_effSnrLatch declaration).
// Signatures: HeBerErrorRateModel "MappingApplied" =
//   TracedCallback<uint64_t uid, double meanUncodedBer, double effectiveSinr,
//                  double chunkSuccess, uint64_t nbits> (he-ber-error-rate-model.h);
//   spectrum model "MimoRx" = TracedCallback<uint64_t uid, uint32_t txNode,
//                  uint32_t rxNode, double effectiveSinr, double per,
//                  uint32_t rank> (sionna-spectrum-propagation-loss-model.h:275).
// ---------------------------------------------------------------------------
void
SisoEffectiveSinrTrace(uint32_t staNodeId,
                       uint64_t ppduUid,
                       double meanUncodedBer,
                       double effectiveSinrLinear,
                       double chunkSuccess,
                       uint64_t nbits)
{
    (void) meanUncodedBer;
    (void) chunkSuccess;
    (void) nbits;
    ++g_effSnrSisoFires;
    auto& latch = g_effSnrLatch[staNodeId];
    ++latch.seq;
    latch.effectiveSinrDb = LinearSnrToDb(effectiveSinrLinear);
    latch.ppduUid = ppduUid;
}

void
MimoRxEffectiveSinrTrace(uint64_t ppduUid,
                         uint32_t txNodeId,
                         uint32_t rxNodeId,
                         double effectiveSinrLinear,
                         double per,
                         uint32_t rank)
{
    (void) txNodeId;
    (void) per;
    (void) rank;
    if (g_staNodeIds.find(rxNodeId) == g_staNodeIds.end())
    {
        return; // AP or other non-STA receiver: no phy_rx row exists for it
    }
    ++g_effSnrMimoFires;
    auto& latch = g_effSnrLatch[rxNodeId];
    ++latch.seq;
    latch.effectiveSinrDb = LinearSnrToDb(effectiveSinrLinear);
    latch.ppduUid = ppduUid;
}

// ---------------------------------------------------------------------------
// Throughput sampling (beamforming example report pattern, per STA).
// ---------------------------------------------------------------------------
void
ReportThroughput()
{
    const Time now = Simulator::Now();
    const double seconds = (now - g_lastReport).GetSeconds();
    for (auto& sta : g_stas)
    {
        const uint64_t total = sta.sink->GetTotalRx();
        const uint64_t bytes = total - sta.lastReportBytes;
        sta.lastReportBytes = total;
        g_throughputSeries << std::setprecision(12) << now.GetSeconds() << ',' << sta.index
                           << ',' << sta.nodeId << ',' << g_reportIntervalMs << ',' << bytes
                           << ',' << bytes * 8.0 / seconds / 1e6 << '\n';
    }
    g_lastReport = now;
    if (now < Seconds(g_runS))
    {
        Simulator::Schedule(std::min(Seconds(g_reportIntervalMs / 1000.0), Seconds(g_runS) - now),
                            &ReportThroughput);
    }
}

void
StartTraffic()
{
    g_lastReport = Simulator::Now();
    for (auto& sta : g_stas)
    {
        const uint64_t total = sta.sink->GetTotalRx();
        sta.bytesBaseline = total;
        sta.lastReportBytes = total;
    }
    Simulator::Schedule(Seconds(g_reportIntervalMs / 1000.0), &ReportThroughput);
}

} // namespace

int
main(int argc, char* argv[])
{
    CommandLine cmd(__FILE__);
    cmd.AddValue("scene", "Absolute path to the Mitsuba scene XML", g_scene);
    cmd.AddValue("serverUrl", "Running Sionna server (ZeroMQ)", g_serverUrl);
    cmd.AddValue("apPositions", "AP positions x,y,z (semicolon-separated for multiple BSSs)",
                 g_apPositions);
    cmd.AddValue("staPositions", "STA positions x,y,z (semicolon-separated)", g_staPositions);
    cmd.AddValue("staBss", "BSS (AP) index per STA, semicolon-separated (default all 0)",
                 g_staBss);
    cmd.AddValue("perBssSsid", "Use a separate SSID for each configured BSS", g_perBssSsid);
    cmd.AddValue("apAntennas", "AP TX antennas, 1-8", g_apAntennas);
    cmd.AddValue("staAntennas", "STA RX antennas, 1-4", g_staAntennas);
    cmd.AddValue("mimoMode", "siso, beamforming (single-link MRT), or spatial-multiplexing (fixed MCS)",
                 g_mimoMode);
    cmd.AddValue("channel", "WiFi channel number", g_channel);
    cmd.AddValue("channelWidth", "Channel width in MHz (20/40/80)", g_channelWidth);
    cmd.AddValue("txPowerDbm", "Transmit power in dBm", g_txPowerDbm);
    cmd.AddValue("noiseFigureDb", "Receiver noise figure in dB", g_noiseFigureDb);
    cmd.AddValue("seed", "RNG seed shared by ns-3 and the Sionna server", g_seed);
    cmd.AddValue("run", "Simulation time in s", g_runS);
    cmd.AddValue("trafficStart", "Traffic start time in s", g_trafficStartS);
    cmd.AddValue("dataRateMbps", "OnOff application data rate in Mb/s", g_dataRateMbps);
    cmd.AddValue("rateAdaptation", "fixed or minstrel", g_rateAdaptation);
    cmd.AddValue("mcs", "Fixed HE MCS when rateAdaptation=fixed (0-11)", g_mcs);
    cmd.AddValue("mode", "Sionna server mode (2 = P2MP)", g_mode);
    cmd.AddValue("subMode", "Sionna server sub-mode", g_subMode);
    cmd.AddValue("caching", "Enable ns-3 propagation caching", g_caching);
    cmd.AddValue("outputDir", "Directory for kpi.csv/phy_rx.csv/meta.csv", g_outputDir);
    cmd.AddValue("reportIntervalMs", "Throughput sampling interval in ms", g_reportIntervalMs);
    cmd.AddValue("verbose", "Enable Sionna logging", g_verbose);
    cmd.AddValue("dualPolarization",
                 "Use one dual-polarized element per two-port SU-MIMO endpoint",
                 g_dualPolarization);
    cmd.AddValue("rtsCts", "Protect unicast Wi-Fi exchanges with RTS/CTS", g_rtsCts);
    cmd.Parse(argc, argv);

    // ---- validation (fail fast) ----
    NS_ABORT_MSG_IF(g_scene.empty(), "scene is required (absolute path)");
    NS_ABORT_MSG_IF(!std::filesystem::path(g_scene).is_absolute(),
                      "scene must be an absolute path: " << g_scene);
    const bool spatialMultiplexing = g_mimoMode == "spatial-multiplexing";
    NS_ABORT_MSG_IF(g_dualPolarization &&
                        (!spatialMultiplexing || g_apAntennas != 2 || g_staAntennas != 2),
                    "dualPolarization requires 2x2 SU spatial multiplexing");
    NS_ABORT_MSG_IF(g_mimoMode != "siso" && g_mimoMode != "beamforming" && !spatialMultiplexing,
                      "mimoMode must be siso, beamforming, or spatial-multiplexing");
    NS_ABORT_MSG_IF(spatialMultiplexing &&
                        (g_apAntennas < 2 || g_apAntennas != g_staAntennas ||
                         g_rateAdaptation != "fixed"),
                      "spatial-multiplexing needs equal AP/STA array sizes >= 2 and a fixed MCS");
    NS_ABORT_MSG_IF(g_rateAdaptation != "fixed" && g_rateAdaptation != "minstrel",
                      "rateAdaptation must be fixed or minstrel");
    NS_ABORT_MSG_IF(g_apAntennas < 1 || g_apAntennas > 8, "apAntennas must be in [1, 8]");
    NS_ABORT_MSG_IF(g_staAntennas < 1 || g_staAntennas > 4, "staAntennas must be in [1, 4]");
    NS_ABORT_MSG_IF(g_channelWidth != 20 && g_channelWidth != 40 && g_channelWidth != 80,
                      "channelWidth must be 20, 40 or 80");
    NS_ABORT_MSG_IF(g_mimoMode == "beamforming" && g_apAntennas < 2,
                      "beamforming needs apAntennas >= 2");
    // The MRT precoder (MimoPrecodingMatrix::MaximumRatioTransmission) throws
    // "requires exactly one RX antenna"; fail fast with a clear message instead
    // (D-stage5-2: beamforming here is 2Tx->1Rx transmit beamforming).
    NS_ABORT_MSG_IF(g_mimoMode == "beamforming" && g_staAntennas != 1,
                      "beamforming (MRT) requires staAntennas == 1");
    // SionnaMimoMode::SISO requires a 1x1 array (sionna-mimo-helper Validate).
    NS_ABORT_MSG_IF(g_apAntennas > 1 && g_mimoMode == "siso",
                      "siso requires apAntennas == 1");
    NS_ABORT_MSG_IF(g_staAntennas > 1 && g_mimoMode == "siso",
                      "siso requires staAntennas == 1");

    const auto apPositions = ParsePositions(g_apPositions);
    const auto staPositions = ParsePositions(g_staPositions);
    const auto bssOfSta =
        g_staBss.empty() ? std::vector<uint32_t>(staPositions.size(), 0)
                         : ParseBssList(g_staBss, staPositions.size());
    for (const auto bss : bssOfSta)
    {
        NS_ABORT_MSG_IF(bss >= apPositions.size(),
                          "staBss index " << bss << " >= number of APs " << apPositions.size());
    }
    if (g_mimoMode == "beamforming")
    {
        // MRT snapshots are single-user (one directed AP->STA channel).
        NS_ABORT_MSG_IF(apPositions.size() != 1 || staPositions.size() != 1,
                          "beamforming supports exactly 1 AP and 1 STA");
    }

    if (g_verbose)
    {
        LogComponentEnable("SionnaHelper", LOG_LEVEL_DEBUG);
        LogComponentEnable("SionnaPropagationDelayModel", LOG_INFO);
        LogComponentEnable("SionnaPropagationDelayModel", LOG_PREFIX_TIME);
    }

    // ---- nodes ----
    // SetSeed/SetRun before any object creation: the Sionna server receives
    // RngSeedManager::GetSeed()/GetRun() as its channel seed
    // (sionna-helper.cc: randomness->set_ns3_seed/set_ns3_run), so both runs
    // of the determinism test share identical ns-3 and server RNG states.
    RngSeedManager::SetSeed(g_seed);
    RngSeedManager::SetRun(1);

    NodeContainer staNodes, apNodes;
    staNodes.Create(staPositions.size());
    apNodes.Create(apPositions.size());

    SionnaHelper sionnaHelper(g_scene, g_serverUrl);
    g_cache = CreateObject<SionnaPropagationCache>();
    g_cache->SetSionnaHelper(sionnaHelper);
    g_cache->SetCaching(g_caching);
    if (g_apAntennas > 1)
    {
        g_cache->SetOptimize(false); // Keep the full multi-antenna channel matrix.
    }
    if (g_mimoMode == "beamforming")
    {
        g_cache->ConfigureReciprocalStar(apNodes.Get(0)->GetId(),
                                         {staNodes.Get(0)->GetId()});
        g_beamApNode = apNodes.Get(0);
        g_beamStaNode = staNodes.Get(0);
    }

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

    // ---- MIMO configuration (sionna-mimo-helper.h contract) ----
    SionnaMimoConfiguration mimo;
    mimo.mode = g_apAntennas > 1 ? SionnaMimoMode::SU_MIMO_SPATIAL_MULTIPLEXING
                                 : SionnaMimoMode::SISO;
    mimo.effectiveSinrModel = SionnaMimoEffectiveSinrModel::MEAN_UNCODED_BER;
    mimo.txArray.numRows = 1;
    mimo.txArray.numColumns = g_dualPolarization ? 1 : g_apAntennas;
    mimo.rxArray.numRows = 1;
    mimo.rxArray.numColumns = g_dualPolarization ? 1 : g_staAntennas;
    mimo.txArray.horizontalSpacing = mimo.rxArray.horizontalSpacing = 0.5;
    mimo.txArray.verticalSpacing = mimo.rxArray.verticalSpacing = 0.5;
    // ISOTROPIC/"iso" on both sides: matches the Stage-3 iso/iso RT reference
    // (tgax/rt/single_link.py) so path loss stays comparable across stages.
    mimo.txArray.pattern = SionnaMimoAntennaPattern::ISOTROPIC;
    mimo.rxArray.pattern = SionnaMimoAntennaPattern::ISOTROPIC;
    mimo.txArray.polarization = mimo.rxArray.polarization =
        g_dualPolarization ? SionnaMimoPolarization::DUAL : SionnaMimoPolarization::VERTICAL;
    mimo.numTxAntennas = g_apAntennas;
    mimo.numRxAntennas = g_staAntennas;
    mimo.maxNss = spatialMultiplexing ? g_apAntennas : 1;
    mimo.receiverNoiseFigureDb = g_noiseFigureDb;
    if (g_mimoMode == "beamforming")
    {
        // Placeholder of the right size; InstallMrt replaces it before every
        // HE-SU frame (example-su-beamforming-sionna.cc).
        const auto bins = getFFTSize(WIFI_STANDARD_80211ax, g_channelWidth) *
                          SionnaHelper::GUARD_MULTIPLIER;
        std::vector<std::complex<double>> first(g_apAntennas);
        first.front() = 1.0;
        mimo.precodingMatrix =
            MimoPrecodingMatrix::FrequencyFlat(bins, g_apAntennas, 1, first);
    }

    SpectrumWifiPhyHelper apPhyHelper, staPhyHelper;
    // Apply() BEFORE SetChannel etc. (sionna-mimo-helper contract).
    SionnaMimoHelper(mimo).Apply(sionnaHelper, apPhyHelper, staPhyHelper, g_spectrumModel);

    const std::string channelStr =
        "{" + std::to_string(g_channel) + ", " + std::to_string(g_channelWidth) +
        ", BAND_5GHZ, 0}";
    for (auto* phy : {&apPhyHelper, &staPhyHelper})
    {
        phy->SetChannel(spectrumChannel);
        phy->SetErrorRateModel("ns3::NistErrorRateModel");
        phy->Set("TxPowerStart", DoubleValue(g_txPowerDbm));
        phy->Set("TxPowerEnd", DoubleValue(g_txPowerDbm));
        phy->Set("ChannelSettings", StringValue(channelStr));
    }

    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211ax);
    wifi.ConfigHeOptions("GuardInterval", TimeValue(NanoSeconds(800)));
    wifi.ConfigHtOptions("LdpcSupported", BooleanValue(true));
    const UintegerValue rtsThreshold(g_rtsCts ? 0 : 999999);
    if (g_rateAdaptation == "fixed")
    {
        NS_ABORT_MSG_IF(g_mcs > 11, "fixed HE MCS must be in [0, 11]");
        wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
                                     "DataMode",
                                     StringValue("HeMcs" + std::to_string(g_mcs)),
                                     "ControlMode",
                                     StringValue(g_rtsCts ? "OfdmRate6Mbps" : "OfdmRate24Mbps"),
                                     "RtsCtsThreshold",
                                     rtsThreshold);
    }
    else
    {
        wifi.SetRemoteStationManager("ns3::MinstrelHtWifiManager",
                                     "UseLatestAmendmentOnly",
                                     BooleanValue(true),
                                     "RtsCtsThreshold",
                                     rtsThreshold);
    }

    WifiMacHelper mac;
    const Ssid ssid("tgax-ssid");
    mac.SetType("ns3::StaWifiMac",
                "Ssid",
                SsidValue(ssid),
                "ActiveProbing",
                BooleanValue(true));
    const NetDeviceContainer staDevices = wifi.Install(staPhyHelper, mac, staNodes);
    // Effective-SINR diagnostics (option A): connect the spectrum model's
    // "MimoRx" trace HERE (before Simulator::Run): ns-3 trace callbacks are
    // type-checked at connect time, so connecting after the run would silently
    // drop every fire. MRT effective SINR per MIMO PSDU comes from this trace
    // (frequency-selective MIMO branch only; SISO 1x1 never reaches it).
    g_spectrumModel->TraceConnectWithoutContext(
        "MimoRx", MakeCallback(&MimoRxEffectiveSinrTrace));
    // In SISO mode, pre-install a HeBerErrorRateModel wrapper on each STA PHY.
    // The spectrum model creates an identical wrapper lazily on the first HE SU
    // 1x1 payload (sionna-spectrum-propagation-loss-model.cc:1262-1285, found
    // via DynamicCast on the PHY's current model through the InterferenceHelper
    // attribute), so pre-installing keeps that exact mean-uncoded-BER PER path
    // and lets the "MappingApplied" trace be connected. NistErrorRateModel has
    // no RNG (nist-error-rate-model.h), so determinism is unaffected.
    // NOT installed in beamforming mode: there the spectrum model already
    // compressed the frequency-selective SINR to the effective SINR, and a
    // second MeanUncodedBer pass in the wrapper would double-compress.
    if (g_apAntennas == 1)
    {
        for (uint32_t i = 0; i < staDevices.GetN(); ++i)
        {
            auto staPhy = DynamicCast<SpectrumWifiPhy>(
                DynamicCast<WifiNetDevice>(staDevices.Get(i))->GetPhy());
            NS_ABORT_MSG_IF(!staPhy, "STA device has no SpectrumWifiPhy");
            auto wrapper = CreateObject<HeBerErrorRateModel>();
            wrapper->Configure(CreateObject<NistErrorRateModel>());
            staPhy->SetErrorRateModel(wrapper);
            wrapper->TraceConnectWithoutContext(
                "MappingApplied",
                MakeBoundCallback(&SisoEffectiveSinrTrace, staNodes.Get(i)->GetId()));
        }
    }
    mac.SetType("ns3::ApWifiMac",
                "Ssid",
                SsidValue(ssid),
                "BeaconGeneration",
                BooleanValue(true),
                "BeaconInterval",
                TimeValue(MicroSeconds(102400)),
                "EnableBeaconJitter",
                BooleanValue(false));
    const NetDeviceContainer apDevices = wifi.Install(apPhyHelper, mac, apNodes);

    if (g_perBssSsid)
    {
        for (uint32_t i = 0; i < apDevices.GetN(); ++i)
        {
            DynamicCast<WifiNetDevice>(apDevices.Get(i))->GetMac()->SetSsid(
                Ssid("tgax-bss-" + std::to_string(i)));
        }
        for (uint32_t i = 0; i < staDevices.GetN(); ++i)
        {
            DynamicCast<WifiNetDevice>(staDevices.Get(i))->GetMac()->SetSsid(
                Ssid("tgax-bss-" + std::to_string(bssOfSta[i])));
        }
    }

    const NetDeviceContainer allDevices(apDevices, staDevices);
    wifi.AssignStreams(allDevices, 2000000);
    for (uint32_t i = 0; i < allDevices.GetN(); ++i)
    {
        // BlockAck from the first frame so A-MPDU aggregation starts at once.
        DynamicCast<WifiNetDevice>(allDevices.Get(i))
            ->GetMac()
            ->SetAttribute("BE_BlockAckThreshold", UintegerValue(1));
    }
    RegisterWifiDeviceMacs(staDevices);
    RegisterWifiDeviceMacs(apDevices);
    for (uint32_t i = 0; i < staNodes.GetN(); ++i)
    {
        g_staNodeIds.insert(staNodes.Get(i)->GetId());
    }

    if (g_mimoMode == "beamforming")
    {
        DynamicCast<WifiNetDevice>(apDevices.Get(0))
            ->GetPhy()
            ->TraceConnectWithoutContext("PhyTxPsduBegin", MakeCallback(&InstallMrt));
    }

    // ---- mobility (SionnaMobilityModel; positions are reported to server) ----
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::SionnaMobilityModel");
    mobility.Install(apNodes);
    mobility.Install(staNodes);
    for (uint32_t i = 0; i < apNodes.GetN(); ++i)
    {
        apNodes.Get(i)->GetObject<MobilityModel>()->SetPosition(apPositions[i]);
    }
    for (uint32_t i = 0; i < staNodes.GetN(); ++i)
    {
        staNodes.Get(i)->GetObject<MobilityModel>()->SetPosition(staPositions[i]);
    }

    // ---- IP + TCP ----
    InternetStackHelper stack;
    stack.Install(apNodes);
    stack.Install(staNodes);
    Ipv4AddressHelper address;
    // A /24 has 254 host addresses. Full TGax deployments exceed that
    // capacity, while the existing runner and the small smoke runs fit.
    const bool wideSubnet = g_perBssSsid && allDevices.GetN() > 254;
    address.SetBase(wideSubnet ? "10.1.0.0" : "10.1.1.0",
                    wideSubnet ? "255.255.0.0" : "255.255.255.0");
    const Ipv4InterfaceContainer staInterfaces = address.Assign(staDevices);
    address.Assign(apDevices);
    if (!wideSubnet)
    {
        Ipv4GlobalRoutingHelper::PopulateRoutingTables();
    }
    // The full deployment has one directly connected IPv4 subnet. Each
    // node's static routing table already contains its interface route.

    Config::SetDefault("ns3::TcpL4Protocol::SocketType",
                       TypeIdValue(TypeId::LookupByName("ns3::TcpCubic")));
    Config::SetDefault("ns3::TcpSocket::SegmentSize", UintegerValue(1472));

    PacketSinkHelper sinkHelper("ns3::TcpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), 9));
    ApplicationContainer sinkApps;
    for (uint32_t i = 0; i < staNodes.GetN(); ++i)
    {
        ApplicationContainer sink = sinkHelper.Install(staNodes.Get(i));
        sinkApps.Add(sink);
        g_sinks.push_back(StaticCast<PacketSink>(sink.Get(0)));
    }

    ApplicationContainer serverApps;
    for (uint32_t i = 0; i < staNodes.GetN(); ++i)
    {
        const uint32_t apIdx = bssOfSta[i];
        OnOffHelper sender("ns3::TcpSocketFactory",
                           InetSocketAddress(staInterfaces.GetAddress(i), 9));
        sender.SetAttribute("PacketSize", UintegerValue(1472));
        sender.SetAttribute("OnTime", StringValue("ns3::ConstantRandomVariable[Constant=1]"));
        sender.SetAttribute("OffTime", StringValue("ns3::ConstantRandomVariable[Constant=0]"));
        sender.SetAttribute("DataRate",
                            DataRateValue(DataRate(std::to_string(g_dataRateMbps) + "Mb/s")));
        serverApps.Add(sender.Install(apNodes.Get(apIdx)));
    }

    sinkApps.Start(Seconds(0));
    sinkApps.Stop(Seconds(g_runS));
    serverApps.Start(Seconds(g_trafficStartS));
    serverApps.Stop(Seconds(g_runS));

    // ---- Sionna server configuration (after devices, before Start) ----
    sionnaHelper.Configure(get_center_freq(apDevices.Get(0)),
                           g_channelWidth,
                           getFFTSize(WIFI_STANDARD_80211ax, g_channelWidth),
                           getSubcarrierSpacing(WIFI_STANDARD_80211ax),
                           0); // dynamic coherence time
    sionnaHelper.SetMode(g_mode);
    sionnaHelper.SetSubMode(g_subMode);

    // ---- per-STA KPI records ----
    for (uint32_t i = 0; i < staNodes.GetN(); ++i)
    {
        StaKpi sta;
        sta.index = i;
        sta.nodeId = staNodes.Get(i)->GetId();
        sta.bss = bssOfSta[i];
        sta.apNodeId = apNodes.Get(bssOfSta[i])->GetId();
        sta.pos = staPositions[i];
        sta.sink = g_sinks[i];
        g_stas.push_back(sta);
    }

    // ---- output files ----
    std::filesystem::create_directories(g_outputDir);
    g_phyRxOut.open(std::filesystem::path(g_outputDir) / "phy_rx.csv");
    NS_ABORT_MSG_UNLESS(g_phyRxOut, "cannot write " << g_outputDir << "/phy_rx.csv");
    g_phyRxOut << "time_s,rx_node_id,rx_x,rx_y,rx_z,tx_node_id,path_loss_db,rx_power_dbm,"
                  "snr_db,status,packet_uid,packet_size_bytes,effective_snr_db\n";

    g_throughputSeries.open(std::filesystem::path(g_outputDir) / "throughput_series.csv");
    NS_ABORT_MSG_UNLESS(g_throughputSeries, "cannot write throughput_series.csv");
    g_throughputSeries << "time_s,sta_index,rx_node_id,interval_ms,received_bytes,"
                          "throughput_mbps\n";

    g_apTxNssOut.open(std::filesystem::path(g_outputDir) / "ap_tx_nss.csv");
    NS_ABORT_MSG_UNLESS(g_apTxNssOut, "cannot write ap_tx_nss.csv");
    g_apTxNssOut << "time_s,ap_node_id,nss\n";
    for (uint32_t i = 0; i < apDevices.GetN(); ++i)
    {
        auto phy = DynamicCast<WifiNetDevice>(apDevices.Get(i))->GetPhy();
        phy->TraceConnectWithoutContext(
            "PhyTxPsduBegin", MakeBoundCallback(&RecordApTxNss, apNodes.Get(i)->GetId()));
    }

    // ---- PHY traces ----
    Config::Connect("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phy/$ns3::WifiPhy/PhyRxBegin",
                    MakeCallback(&PhyRxBeginTrace));
    Config::Connect("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phy/$ns3::WifiPhy/PhyRxDrop",
                    MakeCallback(&PhyRxDropTrace));
    Config::Connect("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phy/$ns3::WifiPhy/State/RxError",
                    MakeCallback(&PhyRxErrorTrace));
    Config::Connect("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phy/$ns3::WifiPhy/State/RxOk",
                    MakeCallback(&PhyRxOkTrace));
    // (The "MimoRx" effective-SINR trace is connected right after the STA
    // devices are installed -- see option-A block there.)

    // ---- run ----
    Simulator::Schedule(Seconds(g_trafficStartS), &StartTraffic);
    Simulator::Stop(Seconds(g_runS));

    sionnaHelper.Start();
    Simulator::Run();
    if (g_perBssSsid)
    {
        std::ofstream associations(std::filesystem::path(g_outputDir) / "associations.csv");
        NS_ABORT_MSG_UNLESS(associations, "cannot write associations.csv");
        associations << "sta_index,bss,expected_bssid,observed_bssid\n";
        for (uint32_t i = 0; i < staDevices.GetN(); ++i)
        {
            const auto sta = DynamicCast<StaWifiMac>(
                DynamicCast<WifiNetDevice>(staDevices.Get(i))->GetMac());
            const auto ap = DynamicCast<WifiNetDevice>(apDevices.Get(bssOfSta[i]))->GetMac();
            associations << i << ',' << bssOfSta[i] << ',' << ap->GetAddress() << ',';
            if (sta->IsAssociated())
            {
                associations << sta->GetBssid(0);
            }
            associations << '\n';
        }
    }
    Simulator::Destroy();
    sionnaHelper.Destroy();

    // ---- KPI CSV ----
    std::ofstream kpi(std::filesystem::path(g_outputDir) / "kpi.csv");
    NS_ABORT_MSG_UNLESS(kpi, "cannot write kpi.csv");
    kpi << "sta_index,node_id,bss,ap_node_id,x,y,z,rx_ok,rx_error,rx_drop,rx_phy_bytes,"
           "throughput_mbps,mean_snr_db,mean_path_loss_db,mean_rx_power_dbm,"
           "mean_effective_snr_db\n";
    const double measureS = g_runS - g_trafficStartS;
    for (const auto& sta : g_stas)
    {
        const uint64_t received = sta.sink->GetTotalRx() - sta.bytesBaseline;
        const double throughput = received * 8.0 / measureS / 1e6;
        kpi << std::setprecision(12) << sta.index << ',' << sta.nodeId << ',' << sta.bss << ','
            << sta.apNodeId << ',' << sta.pos.x << ',' << sta.pos.y << ',' << sta.pos.z << ','
            << sta.rxOk << ',' << sta.rxError << ',' << sta.rxDrop << ',' << sta.rxPhyBytes << ','
            << throughput << ','
            << (sta.snrCount ? sta.snrSumDb / sta.snrCount
                             : std::numeric_limits<double>::quiet_NaN())
            << ','
            << (sta.pathLossCount ? sta.pathLossSumDb / sta.pathLossCount
                                  : std::numeric_limits<double>::quiet_NaN())
            << ','
            << (sta.rxPowerCount ? sta.rxPowerSumDbm / sta.rxPowerCount
                                 : std::numeric_limits<double>::quiet_NaN())
            << ','
            << (sta.effSnrCount ? sta.effSnrSumDb / sta.effSnrCount
                                : std::numeric_limits<double>::quiet_NaN())
            << '\n';
    }
    kpi.close();
    g_throughputSeries.close();
    g_phyRxOut.close();

    // ---- meta CSV (configuration echo + noise floor) ----
    const double noiseFloorDbm = ComputeNoiseFloorDbm(g_channelWidth, g_noiseFigureDb);
    std::ofstream meta(std::filesystem::path(g_outputDir) / "meta.csv");
    NS_ABORT_MSG_UNLESS(meta, "cannot write meta.csv");
    meta << std::setprecision(12);
    meta << "key,value\n";
    meta << "scene," << g_scene << '\n';
    meta << "server_url," << g_serverUrl << '\n';
    meta << "seed," << g_seed << '\n';
    meta << "run_s," << g_runS << '\n';
    meta << "traffic_start_s," << g_trafficStartS << '\n';
    meta << "channel," << g_channel << '\n';
    meta << "channel_width_mhz," << g_channelWidth << '\n';
    meta << "tx_power_dbm," << g_txPowerDbm << '\n';
    meta << "noise_figure_db," << g_noiseFigureDb << '\n';
    meta << "noise_temperature_k," << WIFI_NOISE_TEMPERATURE_K << '\n';
    meta << "boltzmann_j_per_k," << BOLTZMANN_J_PER_K << '\n';
    meta << "noise_floor_dbm," << noiseFloorDbm << '\n';
    meta << "noise_floor_formula,k*T*B*10^(NF/10);T=290.0K;B=channel_width_mhz*1e6\n";
    meta << "fft_size," << getFFTSize(WIFI_STANDARD_80211ax, g_channelWidth) << '\n';
    meta << "subcarrier_spacing_hz," << getSubcarrierSpacing(WIFI_STANDARD_80211ax) << '\n';
    meta << "mimo_mode," << g_mimoMode << '\n';
    meta << "ap_antennas," << g_apAntennas << '\n';
    meta << "sta_antennas," << g_staAntennas << '\n';
    meta << "rate_adaptation," << g_rateAdaptation << '\n';
    meta << "mcs," << g_mcs << '\n';
    meta << "data_rate_mbps," << g_dataRateMbps << '\n';
    meta << "mode," << g_mode << '\n';
    meta << "sub_mode," << g_subMode << '\n';
    meta << "caching," << (g_caching ? "true" : "false") << '\n';
    meta << "antenna_pattern,iso\n";
    meta << "array_polarization," << (g_dualPolarization ? "VH" : "V") << '\n';
    meta << "rts_cts," << (g_rtsCts ? "true" : "false") << '\n';
    // Effective-SINR diagnostics (option A): model + export source per mode.
    meta << "effective_snr_model,mean_uncoded_ber\n";
    meta << "effective_snr_source,"
         << (g_apAntennas == 1
                 ? "HeBerErrorRateModel MappingApplied (per-STA wrapper, SISO 1x1 HE SU)"
                 : "SionnaSpectrumPropagationLossModel MimoRx (SU beamforming)")
         << '\n';
    meta << "ipv4_prefix," << (wideSubnet ? "10.1.0.0/16" : "10.1.1.0/24") << '\n';
    meta << "num_aps," << apNodes.GetN() << '\n';
    meta << "num_stas," << staNodes.GetN() << '\n';
    meta << "ap_positions," << g_apPositions << '\n';
    meta << "sta_positions," << g_staPositions << '\n';
    meta << "bss_of_sta," << g_staBss << '\n';
    meta.close();

    // Trace diagnostics (Stage-5 debugging): how often each PHY RX trace fired
    // and why rows were (not) written.
    std::ofstream diag(std::filesystem::path(g_outputDir) / "diagnostics.csv");
    NS_ABORT_MSG_UNLESS(diag, "cannot write diagnostics.csv");
    diag << "key,value\n";
    diag << "rx_ok_trace_fired," << g_diag.rxOkFired << '\n';
    diag << "rx_error_trace_fired," << g_diag.rxErrorFired << '\n';
    diag << "rx_drop_trace_fired," << g_diag.rxDropFired << '\n';
    diag << "phy_rx_begin_trace_fired," << g_diag.beginFired << '\n';
    diag << "phy_rx_begin_stored," << g_diag.beginStored << '\n';
    diag << "finalize_calls," << g_diag.finalizeCalls << '\n';
    diag << "finalize_skipped_node_filter," << g_diag.finalizeSkippedNodeFilter << '\n';
    diag << "finalize_skipped_dedup," << g_diag.finalizeSkippedDedup << '\n';
    diag << "rows_written," << g_diag.rowsWritten << '\n';
    diag << "reject_not_data_frame," << g_diag.rejectNotDataFrame << '\n';
    diag << "reject_no_sta," << g_diag.rejectNoSta << '\n';
    diag << "pathloss_from_packet_tag," << g_diag.pathlossFromPacketTag << '\n';
    diag << "pathloss_from_begin_latch," << g_diag.pathlossFromBeginLatch << '\n';
    diag << "pathloss_unavailable," << g_diag.pathlossUnavailable << '\n';
    // Effective-SINR diagnostics (option A).
    diag << "eff_snr_siso_mapping_fired," << g_effSnrSisoFires << '\n';
    diag << "eff_snr_mimo_trace_fired," << g_effSnrMimoFires << '\n';
    diag << "eff_snr_rows_with," << g_effSnrRowsWith << '\n';
    diag << "eff_snr_rows_without," << g_effSnrRowsWithout << '\n';
    for (const auto& s : g_rejectedSamples)
    {
        diag << "rejected_sample," << s.reason << ',' << s.uid << ',' << s.size << ',' << s.hex
             << '\n';
    }
    diag.close();

    std::cout << "tgax_wifi_sim: " << apNodes.GetN() << " AP(s), " << staNodes.GetN()
              << " STA(s), mimoMode=" << g_mimoMode << ", apAntennas=" << g_apAntennas
              << ", staAntennas=" << g_staAntennas << ", noiseFloor=" << noiseFloorDbm
              << " dBm -> " << g_outputDir << std::endl;

    return 0;
}