# Phase 6 plan: MU-MIMO realism and fair SU/MU comparison, 19 November 2026

Baseline: `cc308a9` on `feature/su-mimo-minimal` plus the working tree of
19 November 2026. Source: the review of 19 November 2026, recorded in the model
document (`mimo-model.md`, section 7 "Offener Befund" and section 8).
Implementer: Claude, following the workspace rules in `README.md`.

## Goal

Make the DL MU-MIMO results defensible as research results, in this order:

1. Prove that the MU abstraction actually decides PHY packet outcomes.
2. Remove the systematic advantages MU currently has over SU (rate selection,
   coding, guard interval, CSI used by the SU fallback).
3. Add the two missing realism effects with the largest expected impact:
   quantized MU feedback, and sounding airtime with the CSI age it causes.
4. Support every reasonable combination of APs, STAs, antennas and streams per
   STA with minimal code (6.9, 6.10).

Everything else stays out of scope (see the end of this plan).

## Rules for every subphase

These follow the workspace `README.md`:

- Each subphase is implemented as **one** complete unit. Scope and acceptance
  criteria below are fixed in advance; extra goals become later work.
- New validation tests are added and run automatically, sequentially, after the
  edits have stabilized. Build and test runs may be delegated to cheaper
  subagents with a short brief (paths, requirements, acceptance criteria). No
  parallel test runs on the shared tree.
- `mimo-model.md` (German, with formulas) is updated to the new state.
  Dated evidence goes into `doc/mimo-entwicklung-und-validierung.md`. The PDF is
  rendered exactly once after the final documentation edit of the subphase and
  validated (page count, headings present, no renderer errors).
- One git commit per subphase, containing only that subphase's files.
- Changes to ns-3 core and ns3sionna stay minimal and documented. A new
  behavior that would change existing references is opt-in. A defect fix may
  change references; the change is then justified in the commit and the
  protocol.
- Unsupported settings fail when the run is configured, with a message that
  names the limit and the option to change. The README lists these limits for
  agents (Context7 indexes the README).
- Every subphase keeps the existing suites green: `sionna`, `dl-mu-mimo-ru`,
  `he-dl-mu-spectrum-ru`, `dl-mu-mimo-runtime`, `ul-mu-mimo`,
  `he-ul-mu-mimo-phy-adapter`, `he-effective-sinr-mapping`,
  `sionna-mimo-csi-feedback`, `sionna-ideal-rate`, all `sionna-example-*`
  suites, and the Python contract tests.

## Validation environment

- Builds, tests and live runs: the GPU server ai1, in the user's existing
  checkout `~/ns-allinone-3.40/ns-3.40` on `feature/su-mimo-minimal`. Commit
  locally, push to the GitHub remote, then `git pull --ff-only` on ai1. Never
  create separate working copies on ai1. ai1 is shared: check `nvidia-smi` and
  `htop` before long runs; temporary outputs go to `/tmp` and are removed.
- Local machine: editing, docs and the PDF (8 cores, conda env `sionna-venv`). A
  `CMakeLists.txt` change triggers a full local rebuild of more than an hour,
  so builds run on ai1.
- Live sweeps use `examples/watchdog-mimo.sh` (`--help` lists every setting).
- The local `sionna-venv` has Sionna 2.0.1; ai1's `sionna-venv` has the
  pinned 2.2.0 (Mitsuba 3.9.1, Dr.Jit 1.5.0). Unit and native acceptance tests
  use the deterministic fixed-CFR path or frozen CFR data and need no ray
  tracing. Live ray-tracing checks are named as such below (6.9, 6.10). They
  run only on ai1 and only after asking, because its GPU is shared. I ask
  before changing either environment.

## Overview

| # | Subphase | Size | Depends on |
| --- | --- | --- | --- |
| 6.1 | MU example: make the PHY effect real and check it automatically (done 27 Nov 2026) | S | – |
| 6.2 | Standard-compliant, comparable MU TxVector (done 27 Nov 2026) | S | 6.1 |
| 6.3 | Scheduler as ns-3 object, shared rate scoring, stock snapshot provider (done 27 Nov 2026) | M | 6.2 |
| 6.4 | Same rate-selection class for SU and MU (done 27 Nov 2026) | M | 6.3 |
| 6.5 | Per-transmitter adapter state, consistent CSI for the SU fallback (done 27 Nov 2026) | M | 6.3 |
| 6.6 | Quantized MU feedback (done 2 Dec 2026) | L | 6.5 |
| 6.7 | Sounding airtime and sounding-driven CSI age (done 3 Dec 2026) | L | 6.6 |
| 6.8 | SNR-aware MMSE precoder (done 2 Dec 2026) | S | 6.3 |
| 6.9 | Multi-antenna stations and several streams per station (done 8 Dec 2026, minimal) | L | 6.8 |
| 6.10 | Several APs | M | 6.9 |
| 6.11 | Phase example and end-to-end comparison | M | 6.1–6.10 |

---

### 6.1 MU example: make the PHY effect real and check it automatically

**Status.** Done on 27 November 2026; evidence in protocol section 7.20. The
cause was confirmed (constant −60.02 dBm at the PHY before the fix). The SU MRT
target is 36.976285 dB; "37.0 dB" below is rounded.

**Problem.** `examples/ns3_wifi_mumimo.cc` adds a
`ConstantSpectrumPropagationLossModel` (60 dB) and then the Sionna adapter to
the same channel. In ns-3.40, `SpectrumPropagationLossModel::
CalcRxPowerSpectralDensity` calls the next model with the *original* parameters
and replaces the result, so the adapter's equivalent PSD is discarded. The
reference log shows `model_PER=1` cases with zero failures, identical goodput
for all MU methods, and an SU diagnostic SNR of ~97 dB instead of ~37 dB.

**Scope.**

- Confirm the cause with one run before the fix (log the PSD the PHY receives).
- Replace the constant spectrum loss with a scalar `PropagationLossModel` of
  60 dB (`MatrixPropagationLossModel` with a 60 dB default), so the adapter is
  the only spectrum model.
- Count payload failures, not just `PhyRxDrop`. First check which ns-3.40
  trace fires on a failed payload decode, then count per user.
- Record the mean model PER over all PPDUs per user instead of the last value.
- Extend `--verify`: for every time-invariant case (current CSI, and the
  orthogonal or correlated channel with ZF or RZF), the empirical PER must lie
  inside the two-sided 99 % binomial interval around the mean model PER; the SU
  MRT SINR must equal $2\rho$ with $\rho$ from 0 dBm, 60 dB, 20 MHz and 7 dB NF.
- No ns-3 core patch for the chaining behavior. It is documented in the model
  document (section 6.8) instead.

**Acceptance.**

- The cause is confirmed or refuted by the logged PSD. If refuted, I stop and
  report before changing anything else.
- The new `test/sionna-example-mumimo.reflog` passes the consistency check in
  every time-invariant case. `mu-rzf`/correlated/current shows the predicted
  failures. Goodput differs between methods where the model says it should.
- SU MRT diagnostic SINR is 37.0 dB within 1e-6 dB.
- The model document's open finding is closed, and a correction note is added
  to the protocol.

**Files.** `examples/ns3_wifi_mumimo.cc`, `test/sionna-example-mumimo.reflog`,
docs.

### 6.2 Standard-compliant, comparable MU TxVector

**Status.** Done on 27 November 2026; protocol 7.21. LDPC only takes effect
at the receiver with the ns-3.40 coding patch from protocol 7.23.

**Problem.** The MU TxVector is always BCC with MCS 0–9. 802.11ax requires LDPC
for RUs larger than 242 tones, so MU at 40/80/160 MHz is non-compliant. The
SU monolith defaults to LDPC, so SU and MU differ in coding. In the
`IDEAL_CSI` path, `MuVector` (`helper/sionna-mimo-helper.cc`) hardcodes an
800 ns guard interval.

**Scope.**

- Use the `HeConfiguration` guard interval in every MU TxVector.
- Set LDPC when the AP and every group member support it; then allow each
  user's supported HE MCS set, up to MCS 11.
- BCC only for RUs up to 242 tones and MCS up to 9. A BCC group on a larger
  RU falls back to SU with the diagnostic outcome `bcc_ru_not_allowed`.
- MU monolith: one `ldpc` option drives both SU and MU; `config.txt` records
  the coding of each path.

**Acceptance.**

- Native test: MU TxVectors at 40, 80 and 160 MHz use LDPC when it is
  supported; a BCC group on a 484-tone RU is refused; a 1600 ns or 3200 ns GI is
  honored in the `IDEAL_CSI` path.
- With BCC and 800 ns GI, the 6.1 MU example reference is byte-identical.

**Files.** `helper/sionna-mimo-helper.cc`, `test/dl-mu-mimo-runtime-test-suite.cc`,
`examples/performance-sionna-mumimo-monolith.cc`, docs.

### 6.3 Scheduler as ns-3 object, shared rate scoring, stock snapshot provider

**Status.** Done on 27 November 2026; protocol 7.22 and 7.25. The "fixed-CFR"
monolith check ran as short live runs on ai1 (the monolith has no fixed-CFR
mode), compared byte-wise for MAC/PHY CSVs and within GPU noise for SINR.

**Problem.** The scheduler is a ~700-line class in an anonymous namespace of
the helper file, without its own TypeId, attributes or traces. Every
application must hand-write the snapshot provider; the MU monolith's provider
hardcodes the RX array identity again.

**Scope (refactor, no behavior change).**

- Move the scheduler to `model/sionna-dl-mu-mimo-scheduler.{h,cc}` with a
  TypeId, attributes for scheduling policy and rate control, a decision trace,
  and readable counters (MU PPDUs, rejected groups).
- Move the score $S$ and the MCS search (model section 5.22) into a shared
  function that 6.4 can reuse.
- Add a stock provider factory to the helper, for example
  `SionnaMimoHelper::CreateCacheSnapshotProvider(cache, apNode, staNodes)`. It
  reproduces the monolith's behavior (freeze per timestamp, grid checks) and
  takes the RX array identity from the configuration.
- The MU monolith uses the factory instead of its own lambda.

**Acceptance.**

- `ns3_wifi_mumimo` output and all ExampleAsTest references are byte-identical
  before and after.
- A short fixed-CFR run of the MU monolith produces byte-identical CSVs before
  and after.
- New unit tests cover the provider factory and the attributes.

**Files.** new scheduler files, `helper/sionna-mimo-helper.{h,cc}`,
`CMakeLists.txt`, MU monolith, tests, docs.

### 6.4 Same rate-selection class for SU and MU

**Status.** Done on 27 November 2026; protocol 7.24 and 7.25. The PER check
exposed the ns-3.40 receiver coding defect (protocol 7.23).

**Problem.** MU defaults to genie rate selection, while SU uses Minstrel, which
the protocol (7.19) shows can lose more than 100 % against the best fixed
rate. The SU vs MU gain therefore mixes rate control with spatial
multiplexing.

**Scope.**

- New `SionnaIdealRateWifiManager` in contrib (no core change). For each data
  frame it evaluates every allowed (NSS, MCS) on the current CSI, with the same
  SU precoding the run uses (SVD or MRT), and picks the maximum of the shared
  score from 6.3 for a single user.
- Both monoliths get one `RATE_CONTROL=ideal|minstrel` option. `ideal` uses the
  new manager for SU and `IDEAL_CSI` for MU; `minstrel` uses Minstrel for SU
  and `STATION_MANAGER` for MU. The MU scheduler's SU fallback uses the same
  manager as SU.

**Acceptance.**

- Unit tests on analytic channels: a rank-1 channel selects NSS 1; a
  well-conditioned diagonal channel at high SNR selects full rank. The choice
  equals an exhaustive offline argmax of $S$.
- A saturated UDP run on a fixed 4×4 CFR keeps a constant (NSS, MCS) equal to
  the offline argmax and passes the model vs empirical PER check from 6.1.
- `RATE_CONTROL=minstrel` reproduces the previous references byte-identically.

**Files.** new rate manager files, both monoliths and their `.sh` runners,
tests, docs.

### 6.5 Per-transmitter adapter state, consistent CSI for the SU fallback

**Status.** Done on 27 November 2026; protocol 7.25.

**Problem.** The spectrum adapter keeps one SU precoder, one DL-MU state and
one transmission snapshot, so only one AP per channel works (no OBSS). The
scheduler's SU fallback uses MRT from perfect *current* CSI, while MU uses CSI
at $t_\mathrm{csi}$, which favors SU whenever CSI is aged.

**Scope.**

- Key precoder, DL-MU state and transmission snapshot by transmitter node ID.
  The existing single-transmitter API keeps working and maps to the AP that
  installed it.
- Compute the SU-fallback MRT from the CSI snapshot at $t_\mathrm{csi}$;
  evaluate SINR on the transmission channel at $t_\mathrm{tx}$.

**Acceptance.**

- All single-AP references with current CSI are byte-identical.
- A new test with two APs on one channel and independent MU states: each AP's
  addressed receivers see that AP's precoder; overhearing uses the physical
  channel of the actual transmitter.
- An analytic aged-CSI test shows the expected MRT loss for the SU fallback.

**Files.** `model/sionna-spectrum-propagation-loss-model.{h,cc}`, scheduler,
tests, docs.

### 6.6 Quantized MU feedback

**Status.** Done on 2 December 2026; protocol 7.27 and 7.28. The live
ray-tracing comparison ran on 3 December (protocol 7.29). It found two bugs, fixed
in `e7114dd`: the feedback width had been inferred from Sionna's 3x grid, and the
helper rejected MMSE. Coarse feedback cuts goodput by 86 %, because the
`IDEAL_CSI` rate choice on the estimate misses in both directions. Decided with the user: per-tone 4-bit delta SNR is
modelled and counted in the report size; the average SNR is counted but used
exactly; the tone list is written from memory and documented as unchecked;
the SU fallback uses the SU codebook of the same resolution. Found on the way:
the Givens product order differed from IEEE 802.11 Eq. 19-79 for
$N_\mathrm{tx}\geq3$ and was corrected.

**Problem.** MU only supports perfect, unquantized channel feedback. In real
802.11ax, quantization error of the compressed beamforming report causes the
residual inter-user interference of ZF and caps the SINR at high MCS.

**Scope (single-antenna stations, $N_c=1$).**

- Implement `DlMuMimoFeedbackRepresentation::QUANTIZED_CHANNEL` with the
  existing Givens machinery: per subcarrier group the station reports the
  direction $v_u[k]=h_u^H[k]/\lVert h_u[k]\rVert$ as $N_a=2(N_\mathrm{tx}-1)$
  angles with the HE MU codebooks $(b_\phi,b_\psi)=(7,5)$ or $(9,7)$, grouping
  $N_g\in\{4,16\}$, plus a quantized average SNR.
- Feedback tone indices per bandwidth and $N_g$ come from IEEE 802.11ax and are
  checked against an independent reference table committed under `data/`.
- The AP reconstructs $\hat h_u[k]$ (group value held across the group) and
  builds ZF/RZF from it; SINR always uses the true channel at
  $t_\mathrm{tx}$.
- With quantized feedback, `IDEAL_CSI` rate selection uses the AP's
  reconstructed estimate, not the true channel. With `PERFECT_CHANNEL` nothing
  changes.
- Report the size $N_\mathrm{groups}\cdot\tfrac{N_a}{2}(b_\phi+b_\psi)$ plus the
  SNR field per station, for use in 6.7. MU-exclusive per-tone delta SNR stays
  out of scope.

**Acceptance.**

- Unquantized angles reproduce `PERFECT_CHANNEL` within 1e-10.
- Bit-exact reference angle vectors for $N_\mathrm{tx}=2,4,8$, generated by an
  independent NumPy script in `tools/`.
- On frequency-selective reference channels, residual IUI does not increase
  from (7,5) to (9,7), nor from $N_g=16$ to $N_g=4$.
- The report size matches the formula for 20/40/80 MHz.
- `PERFECT_CHANNEL` results are byte-identical.

**Files.** `model/mimo-csi-feedback.{h,cc}`, `model/dl-mu-mimo-runtime.{h,cc}`,
scheduler, new tool and reference data, tests, docs.

### 6.7 Sounding airtime and sounding-driven CSI age

**Status.** Done on 3 December 2026; protocol 7.30, model section 5.26.
ns-3.40 cannot occupy the medium natively: a station without uplink BA
agreement ignores a BSRP Trigger Frame. Decided with the user: a small core
patch (`ns-3.40-bsrp-qos-null.patch`, one QoS Null with No Ack). The scheduler
sends a padded BSRP TF and a stretched HE TB PPDU that together last
$T_\mathrm{sound}$; NDPA and NDP airtime is folded into the TB PPDU. CSI is the
snapshot at the sequence start, used from its end; current CSI before the first
sounding. All MU stations are sounded every time, one report MCS (default 3)
with equal RUs; perfect feedback is charged as the fine (9,7) report. Not done:
per-station report MCS, sounding part of the group. The saturated-UDP share
check runs in a fixed-channel unit test (2 stations, 20 MHz, $T_s=10$ ms).
Live run (apartment, 1 m/s, 2 s because of the 10-minute limit on the shared
GPU): sounding takes at most 3.5 % of the airtime, but stale CSI cuts goodput by
30 %, 64 % and 89 % at $T_s=10$, 50 and 200 ms.

**Problem.** Sounding costs no airtime, and the live Sionna provider only
supports CSI at the transmission time, so CSI aging never occurs in
Sionna-backed runs.

**Scope.**

- Configurable sounding interval $T_s$; $T_s=0$ keeps today's behavior.
- Analytic duration of one sequence:
  $T_\mathrm{sound}=T_\mathrm{NDPA}+T_\mathrm{NDP}+T_\mathrm{BFRP}+T_\mathrm{report}+3\,\mathrm{SIFS}$,
  computed with native ns-3 PPDU durations. The NDP has one HE-LTF set for
  $N_\mathrm{tx}$ streams; all reports travel in one HE TB PPDU with equal RU
  shares at a configurable report MCS; report sizes come from 6.6.
- The medium is occupied for $T_\mathrm{sound}$ at the first channel access
  after each sounding instant. First step of the subphase: check whether the
  native ns-3.40 trigger path can represent this without core changes, for
  example a solicited HE TB PPDU whose UL length equals the report time.
  **If it cannot, I stop and ask** whether to use a small core patch or analytic
  airtime accounting that is reported separately.
- CSI comes from the last completed sounding: the provider keeps the snapshot
  taken at each sounding instant (bounded history), and a new timing mode uses
  these event times instead of the fixed grid of `ResolveCsiTimestamp`.

**Acceptance.**

- $T_s=0$ reproduces the 6.6 results byte-identically.
- $T_\mathrm{sound}$ matches an independent Python calculation for 2, 4 and 8
  users at 20, 40 and 80 MHz within 1 µs.
- In a saturated fixed-CFR UDP run, the measured sounding airtime share equals
  $T_\mathrm{sound}/T_s$ within 1 % (in-simulation option only).
- Every MU PPDU's CSI age equals its transmission time minus the last completed
  sounding, and is never negative.

**Files.** scheduler, provider factory, `model/mimo-csi-feedback.{h,cc}` or the
runtime timing types, monolith option, tests, docs.

### 6.8 SNR-aware MMSE precoder

**Status.** Done on 2 December 2026; protocol 7.26 and 7.28. The scheduler
supplies $\rho_u$ from its link budget through
`DlMuMimoRuntimeConfiguration::userReferenceSnr`, so unequal station RX gains
need no restriction. With unequal $\rho_u$ this MMSE balances SINRs (model
section 5.14).

**Problem.** RZF runs on the unit-normalized CFR with a free $\alpha$. With
unequal path losses, that is not the MMSE precoder.

**Scope.** Add `DlMuMimoRuntimePrecoder::MMSE` with

\[
  \tilde W[k]=\bar H_\rho^H[k]\bigl(\bar H_\rho[k]\bar H_\rho^H[k]+U I\bigr)^{-1},
  \qquad \bar H_\rho[k]=\mathrm{diag}\bigl(\sqrt{\rho_u}\bigr)\bar H[k],
\]

normalized to $\lVert W[k]\rVert_F^2=U$ as in model section 5.14. ZF and RZF
stay unchanged.

**Acceptance.**

- For equal $\rho_u=\rho$ it equals RZF with $\alpha=U/\rho$ within 1e-12.
- As $\rho\to\infty$ it converges to ZF; as $\rho\to0$ its columns align with
  the matched filter.
- It is deterministic, power-normalized and rejects the same invalid inputs as
  ZF/RZF. A comparison against ZF and RZF on the reference channels is
  documented, without claiming superiority.

**Files.** `model/dl-mu-mimo-link-model.{h,cc}`, `model/dl-mu-mimo-runtime.{h,cc}`,
tests, docs.

### 6.9 Multi-antenna stations and several streams per station

**Status.** Done on 8 December 2026 in a minimal form, decided with the user
after a review the same day; model section 5.27, protocol 7.31. Differences
from the scope below:

- No per-node map and no cut. The reciprocal star canonicalizes every AP/STA
  link to AP→STA, which Sionna traces with `scene.tx_array` at the AP and
  `scene.rx_array` at the station, so $N_\mathrm{tx}\neq N_r$ already works.
  All stations of a run share one antenna count; mixing counts stays open.
- No receive combiner: $n_u=N_r$ (one stream per station antenna). With
  $n_u=N_r$ the combiner is unitary and changes no SINR (model section 5.27);
  $n_u<N_r$ is not offered.
- The station uplink is open loop with up to $N_r$ streams (Minstrel picks
  NSS), not one stream.
- Not done: `precoding=open-loop` for one station, the SU-vs-MU monolith live
  check, and tests of the exact error texts (the tests check rejection).

Original scope (4 December 2026), kept for reference:

**Problem.** Every station has one antenna and receives one stream. The Sionna
server traces one TX array and one RX array for all nodes of a run, so a run
cannot mix antenna counts (for example 8 AP and 4 STA antennas). The MU
monolith therefore cannot run N×M links or MU users with several streams, and
SU N×N still needs the separate SU monolith.

**Scope (minimal; extend existing classes, no new ones).**

- Antennas per node. Sionna RT has no arrays per device: checked on 4 December
  2026, both 2.0.1 (local) and the pinned 2.2.0 (ai1) trace every link with
  the scene-wide `scene.tx_array` and `scene.rx_array`. The server therefore
  keeps its single TX and RX array, and `SionnaPropagationCache` cuts every
  directed CFR to the ports of its sender and receiver.
  - Opt-in. Without a per-node map nothing changes: today's arrays, no cut.
    With the map `nodeId -> (rows, columns)`, every Wi-Fi node of the run
    needs an entry, and both traced arrays become $R\times C$ with $R$ the
    largest row count and $C$ the largest column count over all entries (a
    1×8 AP and 2×2 STAs give 2×8).
  - Only rows and columns are per node. Spacing, element pattern and
    polarization stay those of the TX or RX array of the server. Dual
    polarization is refused with a map.
  - Cut. A node with $r\times c$ elements keeps rows
    $\lfloor (R-r)/2\rfloor\ldots$ and columns $\lfloor (C-c)/2\rfloor\ldots$
    of the traced array. When $R-r$ or $C-c$ is odd, the sub-array centre lies
    half an element spacing ($\lambda/4$ at $\lambda/2$ spacing) off the node
    position; this is documented, not corrected.
  - Normalization. The traced CFR is normalized over all $R\times C$ ports
    (model section 4.3), and the cache rejects a snapshot whose mean power
    differs from 1 by more than 1e-3. After the cut, the cache therefore
    renormalizes the sub-matrix to unit mean power $\bar P_\mathrm{sub}$ and
    adds $-10\log_{10}\bar P_\mathrm{sub}$ dB to that link's wideband loss.
    The physical channel $H_\mathrm{norm}\sqrt{\bar P}$ stays unchanged.
- MU precoder with per-user streams. User $u$ has $N_{r,u}$ antennas and
  $n_u\le\min(N_{r,u},4)$ streams. Its receive combiner $G_u[k]$ holds the first
  $n_u$ left singular vectors of $H_u[k]$. The rows $G_u^H[k]H_u[k]$ of all
  users are stacked, and the existing ZF, RZF or MMSE precoder is applied to the
  stacked $S\times N_t$ channel, $S=\sum_u n_u$. Power: $\lVert
  W[k]\rVert_F^2=S$ (equal power per stream, as the fixed precoder of model
  section 5.13 already does); MMSE uses $S\,I$ and applies $\rho_u$ to every
  row of user $u$. With $N_{r,u}=1$ this is today's precoder exactly.
  Constraint: $S\le\min(N_t,8)$. ZF on the stacked rows also separates the
  streams of one user, so a user gets no SVD gain among its own streams
  (block diagonalization would); this is documented, not added.
- Receiver. User $u$ detects its $n_u$ streams with LMMSE over its $N_{r,u}$
  antennas; the other users' streams $H_uW_{-u}$ enter the interference
  covariance. The per-stream SINRs go into the existing effective-SINR mapping,
  which already handles several streams for SU.
- Scheduler and rates. In MU, every user gets $n_u=$ `streams` (equal for all
  STAs of a run); grouping still only chooses users. Ideal-CSI rates are chosen
  per user for its $n_u$, and the TxVector carries the per-user NSS through
  ns-3.40's `WifiTxVector::SetNss(nss, staId)`.
- SU path. `streams` keeps the SU monolith's meaning: the NSS ceiling of the
  rate control (ideal manager or Minstrel), with SVD precoding for a
  multi-antenna STA; MRT stays for one RX antenna. `precoding=open-loop` adds
  the unprecoded baseline (stream $s$ on antenna $s$). The scheduler's SU
  fallback uses SVD instead of MRT for multi-antenna STAs, with the NSS the
  ideal manager picks for the same CSI. The STA uplink stays at one stream.
- Monolith and watchdog: `staAntennaCount` 1–8 (equal for all STAs of a run),
  `streams` per STA, watchdog list `STA_ANTENNAS`, run name `<n>STA<antennas>`.
  `staAntennaCount=1` sets no per-node map.

**Limits and their error messages.** Each limit is checked when the run is
configured. The message names the limit and the option to change, for example
"streams=3 exceeds staAntennaCount=2". Checked limits: `streams` > STA antennas;
more than 4 streams per MU user (802.11ax); total MU streams > AP antennas or
> 8; a per-node map that misses a Wi-Fi node; a map with a dual-polarized
array; `muFeedback=coarse|fine` or `soundingIntervalMs>0` with
`staAntennaCount>1` (the 6.6 report and the 6.7 report size cover one column,
$N_c=1$).

**Acceptance.**

- With one RX antenna per STA, all existing MU references are byte-identical
  (ZF, RZF, MMSE; fixed and adaptive grouping).
- Unit test: the cut returns exactly the selected rows and columns of the
  traced CFR, renormalized, and $|H_\mathrm{norm}|^2\cdot10^{-L_\mathrm{wb}/10}$
  is unchanged per port within 1e-12.
- Live check on ai1 (one short run, after asking): a 2×2 sub-array cut from
  a 4×4 trace equals a direct 2×2 trace of the same link (even differences,
  so the centres coincide): relative Frobenius error of the physical CFR per
  link at most 1e-5, wideband loss within 0.01 dB. GPU traces differ by about 1e-6 between server processes.
- Two 2-antenna users with 2 streams each on a 4-antenna AP: residual
  inter-user interference below 1e-10 with ZF, per-stream SINR equal to an
  independent NumPy reference within 1e-9.
- Live check on ai1 (after asking): with one STA, the MU monolith and the SU
  monolith run the 1×1, 2×2, 4×4 and 8×8 SVD points with the same scene,
  positions, seed, `RATE_CONTROL=ideal` and `ldpc=true`. Per point, the mean
  PHY SNR agrees within 0.1 dB and the goodput within 2 %; the protocol lists
  the remaining differences between the two examples.
- Every limit above has a test that checks its error text.

**Files.** `model/sionna-propagation-cache.{h,cc}`,
`model/dl-mu-mimo-link-model.{h,cc}`, `model/dl-mu-mimo-runtime.{h,cc}`,
`model/he-dl-mu-mimo-link-abstraction.{h,cc}`,
`model/sionna-dl-mu-mimo-scheduler.{h,cc}`,
`model/sionna-ideal-rate-wifi-manager.cc`, `helper/sionna-mimo-helper.{h,cc}`,
MU monolith and runner, `watchdog-mimo.sh`, tests, docs. The server keeps
its code; the run sets its TX and RX arrays to $R\times C$ through the
existing array messages.

### 6.10 Several APs

**Problem.** Both monoliths have one AP. Multi-AP studies (co-channel
interference, cell edges, larger scenarios) need several BSSs in one run. The
adapter keeps its state per transmitter since 6.5, but no example installs
more than one AP.

**Scope (minimal).**

- MU monolith option `numAps`: one SSID and one `InstallDownlink` per AP, all
  APs on one channel. AP positions are a `;` list. STAs are listed in AP
  order: with $n$ = `numStas`/`numAps`, AP $k$ serves STAs $kn$ to
  $(k+1)n-1$.
- The SU fallback and the one-STA MRT hook set their precoder per transmitter
  node (`SetPrecodingMatrix(txNodeId, W)`). The reciprocal reverse path is
  configured per AP; 6.9's per-node arrays give every AP its own port count,
  so nothing else changes there.
- Outputs: `config.txt` records each STA's AP; the throughput CSV stays as is.
- Watchdog: several AP positions per placement; run name
  `<APs>AP<antennas>_<STAs>STA<antennas>`, where `<STAs>` is the total.
- Interference between BSSs keeps today's scalar model (see out of scope).

**Limits and their error messages.** `numStas` not divisible by `numAps`;
number of AP positions ≠ `numAps`; more than 8 STAs per AP; a fixed MU group
whose streams (STAs per AP × `streams`, see 6.9) exceed the AP antennas or 8.

**Acceptance.**

- `numAps=1` reproduces the current outputs byte-identically.
- Live checks on ai1 (after asking), same seed and settings as the single-BSS
  runs: two APs that cannot hear each other each reach their single-BSS
  goodput within 2 %; two co-channel APs close together share airtime, so
  each BSS gets clearly less than alone.
- MU groups contain only the STAs of their own AP (scheduler diagnostics).
- Every limit above has a test that checks its error text.

**Files.** MU monolith and runner, `watchdog-mimo.sh`,
`model/sionna-propagation-cache.cc` if the reciprocal setup needs it, tests,
docs. Large scenarios (for example 10 APs and 40 STAs) then need only explicit
positions; their cost grows with the number of node pairs and is not an
acceptance target.

### 6.11 Phase example and end-to-end comparison

**Scope.**

- New example `ns3_wifi_mumimo_realistic.cc`, CPU-only, on deterministic
  frequency-selective channels or frozen Sionna CFR from `data/`, with 4 to 8
  stations. It compares SU and MU with the same coding, GI and rate-selection
  class; ZF and MMSE; perfect and quantized feedback; sounding off and on.
  The sounding comparison needs a channel that changes over time (a
  deterministic time-varying channel or a frozen CFR time series); on a
  static channel only the airtime cost of sounding shows, not the CSI age.
- Machine-readable output, ExampleAsTest reference, model-document section with
  the result table, PDF.

**Acceptance.**

- Each comparison changes one factor at a time, so spatial-multiplexing gain,
  feedback loss and sounding cost are reported separately.
- The model vs empirical PER check from 6.1 passes in every time-invariant
  case; repeated runs are byte-identical.
- All suites listed under "Rules" pass.

---

## Out of scope (later work)

- UL MU-MIMO in the simulation runtime (trigger scheduler, BSRP/BSR, HE TB data).
- OFDMA mixed with MU-MIMO; RUs smaller than the full band.
- Per-antenna power constraint.
- EHT (802.11be) MU.
- Receiver channel-estimation error.
- Beam-pattern-aware interference: PPDUs of other transmitters (other BSSs,
  overheard MU PPDUs) reach a receiver as scalar interference after detection,
  with equal power per transmit antenna instead of their precoder's beam
  pattern; their spatial and frequency covariance is not modelled. Dense
  multi-AP beamforming studies need this.
- Coordinated multi-AP: coordinated beamforming/nulling, joint transmission,
  coordinated spatial reuse, and any scheduling across BSSs.

## Decisions reserved for the user

- 6.1: whether to continue if the logged PSD does not confirm the suspected
  cause.
- 6.7: core patch or analytic accounting, if ns-3.40 cannot represent the
  sounding sequence natively.
- Any change to the `sionna-venv` environment, and long runs on the shared ai1.
- 6.9: whether to delete the SU monolith and the antenna sweep once the MU
  monolith reproduces them.
