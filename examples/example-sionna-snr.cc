/*
 * Copyright (c) 2025 Zubow
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/sionna-helper.h"
#include "ns3/sionna-propagation-cache.h"
#include "ns3/sionna-spectrum-propagation-loss-model.h"
#include "ns3/sionna-utils.h"
#include "ns3/spectrum-signal-parameters.h"
#include "ns3/wifi-link-budget.h"
#include "ns3/wifi-spectrum-value-helper.h"

#include <fstream>

using namespace ns3;

int
main()
{
    // Match the 80 MHz HE channel and static indoor link used by the SNR example.
    constexpr uint16_t centerFrequencyMhz = 5210;
    constexpr uint16_t channelWidthMhz = 80;
    constexpr double txPowerDbm = 20.0;
    constexpr double noiseFigureDb = 9.0;
    const auto subcarrierSpacingHz = getSubcarrierSpacing(WIFI_STANDARD_80211ax);

    RngSeedManager::SetSeed(1);
    RngSeedManager::SetRun(1);
    NodeContainer nodes;
    nodes.Create(2);
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(nodes);
    const auto tx = nodes.Get(0)->GetObject<MobilityModel>();
    const auto rx = nodes.Get(1)->GetObject<MobilityModel>();
    tx->SetPosition(Vector(5.0, 2.05, 1.0));
    rx->SetPosition(Vector(7.0, 2.0, 1.0));

    SionnaHelper sionna("2_rooms_with_door/2_rooms_with_door_open.xml", "tcp://localhost:5555");
    sionna.SetMode(SionnaHelper::MODE_P2P);
    sionna.Configure(centerFrequencyMhz, channelWidthMhz,
                     getFFTSize(WIFI_STANDARD_80211ax, channelWidthMhz), subcarrierSpacingHz);

    auto cache = CreateObject<SionnaPropagationCache>();
    cache->SetSionnaHelper(sionna);
    cache->SetCaching(true);
    auto spectrum = CreateObject<SionnaSpectrumPropagationLossModel>();
    spectrum->SetPropagationCache(cache);

    // Use the same guard bandwidth and HE spacing for the transmit, noise and CFR grids.
    const auto transmitPsd = WifiSpectrumValueHelper::CreateHeOfdmTxPowerSpectralDensity(
        centerFrequencyMhz, channelWidthMhz, WifiLinkBudget::DbToLinear(txPowerDbm - 30.0),
        channelWidthMhz, -20.0, -28.0, -40.0);
    const auto noisePsd = WifiSpectrumValueHelper::CreateNoisePowerSpectralDensity(
        centerFrequencyMhz, channelWidthMhz, subcarrierSpacingHz, noiseFigureDb, channelWidthMhz);
    dumpSpectrumValueToFile(transmitPsd, "he80_txpsd.txt");

    std::ofstream trace("snr-trace.txt");
    NS_ABORT_MSG_UNLESS(trace, "Cannot write snr-trace.txt");
    const auto sample = [&]() {
        const double lossDb = cache->GetPropagationLoss(tx, rx);
        auto signal = Create<SpectrumSignalParameters>();
        signal->psd = transmitPsd->Copy();
        // SpectrumChannel normally applies the scalar loss before invoking the CFR adapter.
        *signal->psd *= WifiLinkBudget::DbToLinear(-lossDb);
        const auto receivePsd = spectrum->CalcRxPowerSpectralDensity(signal, tx, rx);
        const double snrDb = WifiLinkBudget::LinearToDb(Sum(*receivePsd) / Sum(*noisePsd));
        trace << Simulator::Now().GetSeconds() << ' ' << snrDb << ' ' << -lossDb << '\n';
    };
    for (uint32_t timeMs = 0; timeMs < 1000; timeMs += 10)
    {
        Simulator::Schedule(MilliSeconds(timeMs), sample);
    }
    sionna.Start();
    Simulator::Run();
    Simulator::Destroy();
    sionna.Destroy();
}
