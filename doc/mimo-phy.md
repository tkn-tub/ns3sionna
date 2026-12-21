# MIMO PHY reference

This reference describes the supported IEEE 802.11ax abstraction in
ns3sionna 2.0. It covers the numerical channel and its handoff to ns-3.
The full mathematical and implementation record includes the derivations
and historical validation. [Complete model specification (German)](../ns3sionna_mimo_model.md)

## Channel contract

Sionna RT traces the requested directed links at the selected positions,
orientations and simulation time. The server sends delay, scalar wideband
path loss and the normalized complex channel frequency response (CFR)
through ZeroMQ and Protobuf. The propagation cache holds channel states
with validity intervals and supports both single-link and aligned
multi-user snapshots.

For subcarrier $k$, the raw matrix $H[k]$ has $N_r$ receive ports and
$N_t$ transmit ports. Averaging over all tones and port pairs gives

$$
P_{\rm mean}=\frac{1}{K N_r N_t}\sum_{k,r,t}|H[k]_{r,t}|^2,
\quad L_{\rm wb}=-10\log_{10}P_{\rm mean},
\quad \widehat H[k]=H[k]/\sqrt{P_{\rm mean}}.
$$

The normalized CFR has unit mean power across the full tensor. Protobuf
serializes its real and imaginary parts in subcarrier–RX–TX order with
flat index `(k * numRxAntennas + r) * numTxAntennas + t`. Omitted
antenna dimensions preserve the legacy 1×1 interpretation. Explicit array
dimensions count antenna ports, including the polarization factor.

Wideband loss enters the link budget once. Stream power allocation is a
separate operation. [Wire contract and normalization](../ns3sionna_mimo_model.md#4-datenmodell-und-ipc-vertrag)

## Single-user transmission and detection

Let $W[k]$ map streams to transmit ports, and let the diagonal matrix
$P[k]$ specify stream power fractions. Under unit-power precoder columns,
the fractions sum to one on the modeled tone. The open-loop case uses
identity precoding and equal power. A fixed precoder or a helper-selected
MRT or SVD precoder uses the corresponding transmission weights.

Define $A[k]=\widehat H[k]W[k]P[k]^{1/2}$ and let $\rho$ be the
reference SNR from transmit power, wideband loss and receiver noise in
the configured bandwidth. The linear MMSE model computes

$$
E[k]=(I+\rho A[k]^{H}A[k])^{-1}, \qquad
\gamma_s[k]=1/E[k]_{s,s}-1.
$$

This retains frequency selectivity, spatial rank, inter-stream interference
and receiver noise enhancement. With one port at each end and one stream,
it reduces to the scalar per-tone SNR. MRT supports single-stream MISO
with current, perfect CSI. SVD supports equal power and, under its
configuration constraints, quantized feedback and aging. Spatial
water-filling requires current, unquantized CSI.
[Precoding and detection](../ns3sionna_mimo_model.md#5-numerisches-modell-und-phy-kopplung)

## Effective SINR and packet reception

For an HE MCS using modulation $M$, ns-3 applies the AWGN uncoded BER
function $b_M$ to each post-detection symbol SINR on an allocated data tone.
It averages those probabilities over the user's data tones and streams,
then computes $\gamma_{\rm eff}=b_M^{-1}(\overline b)$. Pilots and nulls
are excluded from the data-tone average. The ns-3 error-rate model
accounts for coding and packet reception. `MEAN_UNCODED_BER` is the
default in the supported HE paths. `EESM` is an explicit alternative and
requires a positive caller-supplied beta for each used HE MCS. The
calibrated 1×1 EESM pilot applies only in its matching PHY context.

For matrix-processed HE receptions, the adapter hands `SpectrumWifiPhy`
an equivalent receive PSD. If $P_N$ is receiver noise power and $G$ is
the diversity factor used by the ns-3 error path, the equivalent power
is $\gamma_{\rm eff}P_N/G$. This yields the intended effective SINR in
the absence of external interference. External interference remains a
scalar contribution in the PHY after spatial detection. In the 1×1 HE
default, the BER wrapper maps the per-tone PSD within the reception
chunks. `LEGACY_SISO` selects the original scalar compatibility path.
[PHY coupling](../ns3sionna_mimo_model.md#5-numerisches-modell-und-phy-kopplung)

## Downlink and uplink MU-MIMO

For HE downlink MU, `SionnaMimoHelper::InstallDownlink` configures the AP
scheduler and its receiver and CSI-provider contract. A group uses a
common full-band RU. The implementation supports fixed, ZF, regularized
ZF and SNR-weighted MMSE precoding. Each user's receiver includes
residual cross-user interference and the selected detector. SINR
compression and PER are evaluated separately for each user. The total
scheduled streams fit within the AP transmit array.

All stations in one live multi-antenna MU run share the same receive-array
dimensions. The multi-antenna path uses one stream per station antenna,
up to four per station, with perfect feedback and sounding disabled.
Compressed HE MU feedback supports one receive antenna per station and
the documented bandwidths and tone groupings. Optional periodic
sounding models airtime and CSI age. Feedback availability, grouping and
ideal CSI-based rate selection change the interpretation of results.

For HE uplink MU, the analytical link model and HE-TB adapter support
joint ZF or MMSE detection across simultaneous participants. The example
uses an explicitly arranged trigger exchange. The public helper installs
the downlink scheduler. Configure uplink triggers separately.
[Scheduler and helper API](../ns3sionna_mimo_model.md#6-high-level-api)

## Configuration and interpretation

Use `SionnaMimoHelper` to configure the antenna ports, streams,
precoding, receiver noise figure and effective-SINR mapping. Match the
noise figure at the PHY and the channel adapter. Install a single
`SionnaSpectrumPropagationLossModel` on the channel for MIMO reception.
The helper validates an entire configuration before applying it.

Receiver CSI and time/frequency synchronization are ideal. Live Sionna
RT uses scene-wide transmit and receive arrays. Cross-BSS interference
is scalar at the PHY. The scheduler uses a common full-band RU and
does not combine OFDMA with spatial multiplexing. Sounding accounts for
duration and freshness, without a modeled NDPA/NDP and feedback-frame
exchange. EHT data PPDUs are outside the supported Wi-Fi PHY scope.
[Known limits](../ns3sionna_mimo_model.md#8-bekannte-grenzen)

## Evidence and example entry points

| Evidence | Where to find it |
| --- | --- |
| Analytical CFR, precoding, power and SISO reduction checks | [Native model test suite](../test/sionna-test-suite.cc) |
| Mean-BER mapping and HE data-tone selection | [HE SINR mapping tests](../test/he-effective-sinr-mapping-test-suite.cc) |
| Deterministic SU and DL/UL MU checks | [SU example](../examples/ns3_wifi_sumimo_minimal.cc), [MU example](../examples/ns3_wifi_mumimo.cc) |
| Live 2×2 SU and four-user HE downlink MU | [SU launcher](../examples/example-sumimo-sionna.sh), [DL MU experiment guide](../examples/performance-sionna-mumimo-monolith.md) |
| Reference exports and comparison scope | [Phase-5 contract](phase5-messvertrag.md), [CPU/CUDA study](r6-backend-completion.md) |

See the [README](../README.md#examples) for run commands.
