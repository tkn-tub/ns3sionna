# MIMO PHY reference

This reference describes how ns3sionna 2.0 turns a ray-traced channel into
an IEEE 802.11ax packet reception. See the [live tutorial](tutorial.md) for
run commands and the [complete model specification](../ns3sionna_mimo_model.md)
for full derivations, equations and historical validation.

## Data path

```mermaid
flowchart LR
    RT["Sionna RT"] -->|"Delay, wideband loss, normalized CFR"| Cache["ns-3 propagation cache"]
    Cache --> Link["Precoding and detection"]
    Link --> Map["Effective SINR per receiver"]
    Map --> PHY["SpectrumWifiPhy and Wi-Fi error model"]
```

The Python server traces directed links at the requested simulation time
using the current node positions and orientations. ZeroMQ carries the
Protobuf responses to ns-3. The cache tracks validity intervals and
supports both single links and aligned multi-user snapshots.

## Channel representation and power

For each subcarrier $k$, the raw channel frequency response (CFR)
$H[k]$ has $N_r$ receive ports and $N_t$ transmit ports. For $K$ subcarriers,
the server separates average power from the frequency-selective matrix:

$$
P_{\rm mean}=\frac{1}{K N_r N_t}\sum_{k,r,t}|H[k]_{r,t}|^2,
\qquad
L_{\rm wb}=-10\log_{10}P_{\rm mean},
\qquad
\widehat H[k]=\frac{H[k]}{\sqrt{P_{\rm mean}}}.
$$

The normalized tensor has unit mean power over all subcarriers and port
pairs. Protobuf transmits real and imaginary coefficients in
subcarrier–RX–TX order. The flat index is
`(k * numRxAntennas + r) * numTxAntennas + t`. Omitted antenna dimensions
retain the 1×1 interpretation. Explicit dimensions count ports and
include the polarization factor.

Wideband loss enters the link budget once. Stream power allocation
operates on the normalized channel. [Wire contract and normalization](../ns3sionna_mimo_model.md#4-datenmodell-und-ipc-vertrag)

## Single-user spatial processing

For unit-power precoder columns, let $W[k]$ map streams to transmit ports
and let the diagonal matrix $P[k]$ hold nonnegative stream power fractions
that sum to one on the modeled tone. The open-loop path uses identity
weights and equal power. A fixed precoder or a helper-selected MRT or SVD
precoder supplies the corresponding weights.

With $A[k]=\widehat H[k]W[k]P[k]^{1/2}$ and reference SNR $\rho$ from the
transmit power, wideband loss and receiver noise, the linear MMSE
detector computes

$$
E[k]=\left(I+\rho A[k]^{H}A[k]\right)^{-1},
\qquad
\gamma_s[k]=\frac{1}{E[k]_{s,s}}-1.
$$

Here $E[k]$ is the error covariance and $\gamma_s[k]$ is the
post-detection SINR of stream $s$. This calculation retains frequency
selectivity, spatial rank, inter-stream interference and receiver noise
enhancement. For a single port at each end, it reduces to the scalar
per-tone SNR.

| Precoding | CSI and power allocation |
| --- | --- |
| Open loop | Equal total transmit power allocation across streams |
| Fixed $W[k]$ | Caller-provided weights with validated dimensions and power |
| MRT | One stream over a MISO link with current, perfect CSI |
| SVD | Equal power with supported quantization and aging options. Spatial water-filling uses current, unquantized CSI. |

[Precoding and detector derivations](../ns3sionna_mimo_model.md#5-numerisches-modell-und-phy-kopplung)

## From stream SINR to packet reception

For each receiver, `MEAN_UNCODED_BER` applies the AWGN uncoded BER
function $b_M$ for the selected modulation $M$ to every post-detection
symbol SINR on an allocated data tone. For $K_u$ data tones and $N_s$
streams of user $u$, the map is

$$
\overline b_u=\frac{1}{K_uN_s}\sum_{k,s}b_M\left(\gamma_{u,s}[k]\right),
\qquad
\gamma_{\mathrm{eff},u}=b_M^{-1}\left(\overline b_u\right).
$$

Pilots and nulls are excluded. The Wi-Fi error-rate model evaluates
coded packet reception from the resulting scalar. `EESM` is available
as an explicit alternative and requires a positive caller-supplied beta
for every used HE MCS. The calibrated 1×1 EESM pilot applies in its
matching PHY context.

For matrix-processed HE receptions, the adapter passes an equivalent
receive PSD to `SpectrumWifiPhy`. Let $P_N$ denote the receiver noise
power and $G$ the diversity factor used by ns-3's error path. The equivalent
receive power is $P_{\rm eq}=\gamma_{\rm eff}P_N/G$. With additional scalar
interference power $I$, the PHY uses
$\gamma_{\rm phy}=\gamma_{\rm eff}P_N/(P_N+I)$. This recovers the effective
SINR in the absence of external interference and accounts for array gain
once.

The 1×1 HE default maps the per-tone PSD within the reception chunks
through a BER wrapper. `LEGACY_SISO` selects the original scalar path.
[Effective-SINR mapping and PHY coupling](../ns3sionna_mimo_model.md#5-numerisches-modell-und-phy-kopplung)

## Multi-user processing

### HE downlink

`SionnaMimoHelper::InstallDownlink` configures the AP scheduler and
binds the station devices and the CSI provider. A scheduled group shares
a full-band resource unit. The AP supports fixed, ZF, regularized ZF and
SNR-weighted MMSE precoding. Each receiver accounts for residual
cross-user interference. Effective SINR and PER are evaluated separately
for each user, and the total stream count fits within the AP array.

All stations in one live multi-antenna MU run share the same receive-array
dimensions. The multi-antenna path uses one stream per station antenna,
up to four per station, with perfect feedback and sounding disabled.
Compressed HE MU feedback supports single-antenna stations and the
documented bandwidths and tone groupings. Optional periodic sounding
accounts for airtime and CSI age. Grouping and ideal CSI-based rate
selection influence the observed throughput.

### HE uplink

The analytical link model and HE-TB receive adapter support joint ZF or
MMSE detection across simultaneous participants. The synthetic example
demonstrates an explicitly arranged trigger exchange. The public helper
installs the downlink scheduler. Configure uplink triggers separately.
[Scheduler and helper API](../ns3sionna_mimo_model.md#6-high-level-api)

## Configuration and model limits

Use `SionnaMimoHelper` to configure the antenna ports, stream limits,
precoding, receiver noise figure and effective-SINR mapping. Match the
noise figure at the PHY and the channel adapter. Use one
`SionnaSpectrumPropagationLossModel` per MIMO channel. The helper validates
the configuration before applying it.

| Aspect | Model boundary |
| --- | --- |
| Channel knowledge | Perfect receiver CSI and ideal time and frequency synchronization |
| Live arrays | Scene-wide transmit and receive array definitions |
| External interference | Scalar post-detection contribution, including inter-BSS interference |
| Downlink scheduling | Shared full-band RU for spatial multiplexing. Combined OFDMA and MU-MIMO are outside the modeled scheduler. |
| Sounding | Airtime and CSI age, with no modeled NDPA/NDP or MAC feedback-frame exchange |
| Wi-Fi generation | Supported HE data paths. EHT data PPDUs are outside the supported Wi-Fi PHY scope. |

[Complete assumptions and limitations](../ns3sionna_mimo_model.md#8-bekannte-grenzen)

## Verification and example code

| What to inspect | Source |
| --- | --- |
| CFR contract, power allocation, precoding and the scalar SISO limit | [Native model tests](../test/sionna-test-suite.cc) |
| Mean-BER mapping and HE data-tone selection | [HE SINR mapping tests](../test/he-effective-sinr-mapping-test-suite.cc) |
| Deterministic SU and DL/UL MU checks | [SU example](../examples/ns3_wifi_sumimo_minimal.cc), [MU example](../examples/ns3_wifi_mumimo.cc) |
| Live SU links and four-user downlink MU | [Live tutorial](tutorial.md), [SU launcher](../examples/example-sumimo-sionna.sh), [DL MU experiment guide](../examples/performance-sionna-mumimo-monolith.md) |
| Saved reference studies and comparison scope | [Phase-5 contract](phase5-messvertrag.md), [CPU/CUDA study](r6-backend-completion.md) |
