"""Server-side effective SNR of a MIMO link, mirroring ns-3's SU-MIMO model.

Computed inside the ns3sionna server process from the raw channel frequency
response it already computes per CSI request (``paths.cfr(..., normalize=False)``
-> one ``[n_rx, n_tx, n_sc]`` complex matrix per downlink link). No ns-3 data is
involved. The definition mirrors the ns-3 code path that produces the "MimoRx"
effective SINR, so the dashboard number is a server-side, MCS-free subset of
what ns-3 computes for the same channel:

  WifiLinkBudget::Calculate        (contrib/sionna/model/wifi-link-budget.cc)
    receivedPowerW = 10^((P_tx_dBm - wb_loss_dB - 30)/10)
    thermalNoiseW  = k_B * T * B                (k_B = 1.3803e-23, ns-3.40 value)
    receiverNoiseW = thermalNoiseW * 10^(NF/10)
    referenceSnr   = receivedPowerW / receiverNoiseW        [wideband, linear]

  SuMimoLinkModel::Calculate       (contrib/sionna/model/su-mimo-link-model.cc:58)
    numStreams = n_tx;  streamSnr = referenceSnr / numStreams
    per subcarrier (h_sc = NORMALIZED channel [n_rx, n_tx]):
        M = I_{n_tx} + streamSnr * h_sc^H h_sc
        sinr_stream = max(0, 1/[M^-1]_ss - 1)
    per stream:
        MI_s            = mean_sc log1p(sinr)
        effectiveSinr_s = expm1(MI_s)        [MI-preserving compression over sc]
        SE_s            = mean_sc log2(1 + sinr)

The wideband loss and the normalized channel come from the very same
``normalize_link_cfr`` the server uses for the ns-3 wire format
(contrib/sionna/model/ns3sionna/mimo_data_contract.py:167):
    wb_loss_dB = -10*log10(mean|h|^2),   h_norm = h / sqrt(mean|h|^2).

Differences from the full ns-3 path (documented deviations):
  * bandwidth B: the whole simulated subcarrier grid (B = n_sc * df_sc), not the
    ns-3 RU subset -- the RU tone mapping lives on the ns-3 side (HeRu tables);
  * the final BER-equivalent SINR mapping
    (he-su-mimo-link-abstraction.cc:184) needs the MCS, which
    ChannelStateRequest does not carry (message.proto:142-147), so it stays out
    of scope; we report the per-stream effective SINR instead;
  * ns-3 aborts when n_tx > n_rx (su-mimo-link-model.cc:63); the dashboard
    metric instead evaluates the (degenerate but well-defined) MMSE result so a
    link is never silently dropped;
  * mode 1/2 (classic CFR path) only -- the mode-3 lookahead batch is not
    instrumented;
  * links without any valid ray path arrive as the 300 dB placeholder from
    ``_extract_link_channel`` (near-zero but finite effective SNR).

Per-link aggregation (dashboard choice): ``snr_eff_db`` is
the MEAN over spatial streams of the per-stream effective SINR (linear power),
i.e. the typical per-stream link quality; ``mi_bps_hz`` is the total spectral
efficiency summed over streams. Averaging the per-stream effective SINRs
(rather than mapping the summed MI back to an SNR) deliberately does NOT add a
multiplexing-gain bonus on top of the already multiplexed channel -- that
double counting was the scaling bug of the previous MI-capacity variant.

Pure numpy, never raises: any problem is reported via the ``note`` field.
"""
from __future__ import annotations

import math

import numpy as np

# Boltzmann constant [J/K]: the ns-3.40 InterferenceHelper value, kept identical
# by contrib/sionna/model/wifi-link-budget.cc ("Keep the same Boltzmann constant
# used by ns-3.40 InterferenceHelper"). NOT the SI 1.380649e-23, so the metric
# matches ns-3 bit-for-bit.
BOLTZMANN_J_PER_K = 1.3803e-23
# Thermal noise temperature [K]: ns-3 WIFI_NOISE_TEMPERATURE_K
# (contrib/sionna/model/sionna-spectrum-propagation-loss-model.cc:68).
NOISE_TEMPERATURE_K = 290.0


def wideband_noise_power_w(bandwidth_hz: float, noise_figure_db: float,
                           temperature_k: float = NOISE_TEMPERATURE_K) -> float:
    """Receiver noise power over bandwidth B [W] = k_B * T * B * F
    (WifiLinkBudget::Calculate, wifi-link-budget.cc)."""
    return BOLTZMANN_J_PER_K * temperature_k * (10.0 ** (noise_figure_db / 10.0)) \
        * float(bandwidth_hz)


def reference_snr_linear(tx_power_dbm: float, wb_loss_db: float,
                         bandwidth_hz: float, noise_figure_db: float,
                         temperature_k: float = NOISE_TEMPERATURE_K) -> float:
    """Wideband reference SNR (linear) = receivedPower / receiverNoise."""
    p_rx_w = 10.0 ** ((float(tx_power_dbm) - float(wb_loss_db) - 30.0) / 10.0)
    noise_w = wideband_noise_power_w(bandwidth_hz, noise_figure_db, temperature_k)
    return p_rx_w / noise_w


def _mmse_stream_sinr(ht, stream_snr: float):
    """Per-subcarrier MMSE SINR per stream, mirroring su-mimo-link-model.cc.

    :param ht: (n_sc, n_rx, n_tx) normalized channel
    :param stream_snr: referenceSnr / numStreams (linear)
    :return: (n_sc, n_tx) non-negative SINR (linear)
    """
    n_sc, n_rx, n_tx = ht.shape
    # G_sc = h_sc^H h_sc  ->  (n_sc, n_tx, n_tx), Hermitian PSD.
    g = np.matmul(np.conjugate(np.swapaxes(ht, 1, 2)), ht)
    eye = np.eye(n_tx, dtype=g.dtype)
    mmse = eye[None, :, :] + stream_snr * g
    if n_tx == 1:
        # keep the (n_sc, n_tx) shape so downstream per-stream reductions work
        inv_diag = (1.0 / mmse[:, 0, 0].real)[:, None]
    elif n_tx == 2:
        a = mmse[:, 0, 0].real
        b = mmse[:, 0, 1]
        d = mmse[:, 1, 1].real
        det = a * d - (b.real ** 2 + b.imag ** 2)
        inv_diag = np.empty((n_sc, 2))
        inv_diag[:, 0] = d / det          # (M^-1)_{00} = M_11 / det
        inv_diag[:, 1] = a / det          # (M^-1)_{11} = M_00 / det
    else:
        inv = np.linalg.inv(mmse)
        inv_diag = np.real(np.stack([inv[:, i, i] for i in range(n_tx)], axis=1))
    sinr = 1.0 / np.maximum(inv_diag, 1e-300) - 1.0
    return np.maximum(sinr, 0.0)


def su_mimo_effective_snr_db(h, subcarrier_spacing_hz: float, tx_power_dbm: float,
                             noise_figure_db: float,
                             temperature_k: float = NOISE_TEMPERATURE_K) -> dict:
    """ns-3-modeled effective SNR of one link CFR.

    :param h: complex array [n_rx, n_tx, n_sc] (raw, unnormalized CFR)
    :return: {"snr_eff_db": float|None, "mi_bps_hz": float|None, "n_sc": int,
              "n_rx": int, "n_tx": int, "wb_loss_db": float|None,
              "reference_snr_db": float|None, "per_stream_snr_db": list|None,
              "min_channel_rank": int|None, "noise_power_w": float|None,
              "note": str|None}  -- never raises.
    """
    out = {"snr_eff_db": None, "mi_bps_hz": None, "n_sc": 0, "n_rx": 0,
           "n_tx": 0, "wb_loss_db": None, "reference_snr_db": None,
           "per_stream_snr_db": None, "min_channel_rank": None,
           "noise_power_w": None, "note": None}
    try:
        arr = np.asarray(h)
        if arr.ndim != 3:
            out["note"] = f"expected [n_rx, n_tx, n_sc], got shape {arr.shape}"
            return out
        n_rx, n_tx, n_sc = arr.shape
        out.update(n_sc=int(n_sc), n_rx=int(n_rx), n_tx=int(n_tx))
        if 0 in (n_rx, n_tx, n_sc):
            out["note"] = "empty CFR dimensions"
            return out
        if not np.all(np.isfinite(arr.view(np.float64))):
            out["note"] = "CFR contains non-finite coefficients"
            return out
        if not (float(subcarrier_spacing_hz) > 0.0):
            out["note"] = "subcarrier spacing must be positive"
            return out

        # --- wideband loss + normalized channel (normalize_link_cfr) ---
        mean_power = float(np.mean(np.abs(arr) ** 2))
        if not np.isfinite(mean_power) or mean_power <= 0.0:
            out["note"] = "CFR mean power must be finite and positive"
            return out
        wb_loss_db = float(-10.0 * math.log10(mean_power))
        out["wb_loss_db"] = wb_loss_db
        h_norm = arr / math.sqrt(mean_power)

        # --- wideband link budget (WifiLinkBudget::Calculate) ---
        bandwidth_hz = float(n_sc) * float(subcarrier_spacing_hz)
        noise_w = wideband_noise_power_w(bandwidth_hz, noise_figure_db, temperature_k)
        out["noise_power_w"] = noise_w
        ref_snr = reference_snr_linear(tx_power_dbm, wb_loss_db, bandwidth_hz,
                                       noise_figure_db, temperature_k)
        out["reference_snr_db"] = 10.0 * math.log10(ref_snr)
        if not (ref_snr > 0.0) or not math.isfinite(ref_snr):
            out["note"] = "reference SNR is not positive/finite (link effectively down)"
            return out

        # --- per-subcarrier MMSE SINR per stream (SuMimoLinkModel::Calculate) ---
        num_streams = int(n_tx)
        stream_snr = ref_snr / num_streams
        ht = np.transpose(h_norm, (2, 0, 1))  # (n_sc, n_rx, n_tx)
        sinr = _mmse_stream_sinr(ht, stream_snr)  # (n_sc, n_tx)

        # per-stream MI + spectral efficiency averaged over subcarriers
        mi_per_stream = np.mean(np.log1p(sinr), axis=0)          # (n_tx,)
        se_per_stream = np.mean(np.log2(1.0 + sinr), axis=0)     # (n_tx,)
        eff_snr_per_stream = np.expm1(mi_per_stream)             # (n_tx,) linear

        # minimum channel rank over subcarriers. rank(h_sc) == rank(h_sc^H h_sc)
        # (Hermitian PSD) -> count eigenvalues above a relative tolerance
        # (numpy matrix_rank convention), batched over all subcarriers.
        g = np.matmul(np.conjugate(np.swapaxes(ht, 1, 2)), ht)   # (n_sc, n_tx, n_tx)
        eig = np.linalg.eigvalsh(g)                              # (n_sc, n_tx) real
        wmax = np.max(eig, axis=1, keepdims=True)
        tol = wmax * max(n_rx, n_tx) * np.finfo(float).eps  # numpy matrix_rank tol
        rank_per_sc = np.sum(eig > tol, axis=1)
        out["min_channel_rank"] = int(min(int(min(n_rx, n_tx)), int(rank_per_sc.min())))

        # --- per-link aggregation (mean over streams; see module docstring) ---
        mean_eff_snr = float(np.mean(eff_snr_per_stream))
        out["snr_eff_db"] = 10.0 * math.log10(max(mean_eff_snr, 1e-300))
        out["mi_bps_hz"] = float(np.sum(se_per_stream))
        out["per_stream_snr_db"] = [float(10.0 * math.log10(max(s, 1e-300)))
                                    for s in eff_snr_per_stream]
        if mean_eff_snr <= 0.0:
            out["note"] = "mean effective SNR <= 0 (link effectively down)"
        return out
    except Exception as exc:  # fail-soft contract for the dashboard
        out["note"] = f"snr metric failed: {exc}"
        return out