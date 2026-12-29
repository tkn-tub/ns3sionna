build_lib_example(
    NAME ns3sionna-example-ns3
    SOURCE_FILES example-ns3.cc
    LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libbuildings} ${libinternet} ${libapplications}
)

build_lib_example(
    NAME ns3_wifi_sumimo_minimal
    SOURCE_FILES ns3_wifi_sumimo_minimal.cc
    LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libinternet} ${libapplications}
                      ${libmobility} ${libpropagation} ${libspectrum}
)

build_lib_example(
    NAME ns3_wifi_mimo_awgn_curve
    SOURCE_FILES ns3_wifi_mimo_awgn_curve.cc
    LIBRARIES_TO_LINK ${libsionna} ${libwifi}
)

build_lib_example(
    NAME ns3_wifi_sumimo_precoding
    SOURCE_FILES ns3_wifi_sumimo_precoding.cc
    LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libinternet} ${libapplications}
                      ${libmobility} ${libpropagation} ${libspectrum}
)

build_lib_example(
    NAME ns3_wifi_mumimo
    SOURCE_FILES ns3_wifi_mumimo.cc
    LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libinternet} ${libapplications}
                      ${libmobility} ${libpropagation} ${libspectrum}
)

build_lib_example(
        NAME ns3sionna-example-sionna
        SOURCE_FILES example-sionna.cc
        LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libbuildings} ${libinternet} ${libapplications}
)

build_lib_example(
        NAME ns3sionna-example-passive-irs
        SOURCE_FILES example-passive-irs.cc
        LIBRARIES_TO_LINK ${libsionna} ${libmobility} ${libnetwork} ${libspectrum} ${libwifi}
)

build_lib_example(
        NAME ns3sionna-example-mobility-sionna
        SOURCE_FILES example-mobility-sionna.cc
        LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libbuildings} ${libinternet} ${libapplications}
)

build_lib_example(
        NAME ns3sionna-example-munich-sionna
        SOURCE_FILES example-munich-sionna.cc
        LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libbuildings} ${libinternet} ${libapplications}
)

build_lib_example(
        NAME ns3sionna-example-munich-mobility-sionna
        SOURCE_FILES example-munich-mobility-sionna.cc
        LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libbuildings} ${libinternet} ${libapplications}
)

# Minimal NxN SU-MIMO (SVD): one AP, one station, simple room, TCP.
build_lib_example(
        NAME ns3sionna-example-sumimo-sionna
        SOURCE_FILES example-sumimo-sionna.cc
        LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libinternet} ${libapplications}
                          ${libmobility} ${libpropagation} ${libspectrum}
)

# One AP with 1--8 antennas beamforming (MRT) to one station, Munich, TCP.
build_lib_example(
        NAME ns3sionna-example-su-beamforming-sionna
        SOURCE_FILES example-su-beamforming-sionna.cc
        LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libinternet} ${libapplications}
                          ${libmobility} ${libpropagation} ${libspectrum}
)

build_lib_example(
        NAME ns3sionna-example-sionna-spectrummodel
        SOURCE_FILES example-sionna-spectrummodel.cc
        LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libbuildings} ${libinternet} ${libapplications}
)

build_lib_example(
        NAME ns3sionna-example-optimized-sionna
        SOURCE_FILES example-optimized-sionna.cc
        LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libbuildings} ${libinternet} ${libapplications}
)

build_lib_example(
        # todo: not yet implemented
        NAME ns3sionna-example-sionna-snr
        SOURCE_FILES example-sionna-snr.cc
        LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libbuildings} ${libinternet} ${libapplications}
)

# sensing examples

build_lib_example(
        NAME ns3sionna-example-sionna-sensing
        SOURCE_FILES example-sionna-sensing.cc
        LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libbuildings} ${libinternet} ${libapplications}
)

build_lib_example(
        NAME ns3sionna-example-sionna-sensing-mobile
        SOURCE_FILES example-sionna-sensing-mobile.cc
        LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libbuildings} ${libinternet} ${libapplications}
)


build_lib_example(
        NAME ns3sionna-example-sionna-micro-doppler-attached-phone
        SOURCE_FILES example-sionna-micro-doppler-attached-phone.cc
        LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libbuildings} ${libinternet} ${libapplications}
)

# performance & benchmark scripts

build_lib_example(
        NAME ns3sionna-performance-ns3
        SOURCE_FILES performance-ns3.cc
        LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libbuildings} ${libinternet} ${libapplications}
)

build_lib_example(
        NAME ns3sionna-performance-sionna
        SOURCE_FILES performance-sionna.cc
        LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libbuildings} ${libinternet} ${libapplications}
)

build_lib_example(
    NAME ns3_wifi_sumimo_benchmark
    SOURCE_FILES ns3_wifi_sumimo_benchmark.cc
    LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libspectrum}
)

build_lib_example(
    NAME ns3_sionna_cache_ipc_benchmark
    SOURCE_FILES ns3_sionna_cache_ipc_benchmark.cc
    LIBRARIES_TO_LINK ${libsionna} ${libnetwork} ${libmobility}
)

build_lib_example(
    NAME ns3_sionna_live_benchmark
    SOURCE_FILES ns3_sionna_live_benchmark.cc
    LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libnetwork} ${libmobility} ${libspectrum}
)

build_lib_example(
    NAME ns3_wifi_ber_mapping
    SOURCE_FILES ns3_wifi_ber_mapping.cc
    LIBRARIES_TO_LINK ${libsionna} ${libwifi}
)
# ns-3.40 filters imported targets from build_lib_example's dependency list.
if(TARGET ns3_wifi_ber_mapping)
    target_link_libraries(ns3_wifi_ber_mapping protobuf::libprotobuf)
endif()

# Entry point used by performance-sionna-tcp.sh and watchdog.sh.
build_lib_example(
    NAME ns3sionna-performance-sionna-tcp
    SOURCE_FILES performance-sionna-tcp.cc
    LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libinternet} ${libapplications}
                      ${libmobility} ${libpropagation} ${libspectrum}
)

# TCP-style, one-AP/many-STA MIMO experiment with opt-in packet diagnostics.
build_lib_example(
    NAME ns3sionna-performance-sionna-mimo-monolith
    SOURCE_FILES performance-sionna-mimo-monolith.cc
    LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libinternet} ${libapplications}
                      ${libmobility} ${libpropagation} ${libspectrum}
)

# Four-user TCP MU-MIMO experiment using the native helper-installed scheduler.
build_lib_example(
    NAME ns3sionna-performance-sionna-mumimo-monolith
    SOURCE_FILES performance-sionna-mumimo-monolith.cc
    LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libinternet} ${libapplications}
                      ${libmobility} ${libpropagation} ${libspectrum}
)

build_lib_example(
    NAME ns3sionna-tgax-wifi-sim
    SOURCE_FILES tgax/tgax/ns3/tgax_wifi_sim.cc
    LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libinternet} ${libapplications}
                      ${libmobility} ${libpropagation} ${libspectrum}
)

build_lib_example(
    NAME ns3sionna-example-munich-crowd
    SOURCE_FILES example-munich-crowd.cc
    LIBRARIES_TO_LINK ${libsionna} ${libwifi} ${libinternet} ${libapplications}
                      ${libmobility} ${libpropagation} ${libspectrum}
)
