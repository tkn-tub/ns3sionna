"""Unit tests for dashboard.snr_metric (ns-3-mirrored effective SNR).

The closed forms are checked against hand-computed identities derived from the
ns-3 source (wifi-link-budget.cc + su-mimo-link-model.cc), not against the
implementation re-run inline (no tautological tests).
"""
import math

import numpy as np
import pytest

from dashboard.snr_metric import (BOLTZMANN_J_PER_K, NOISE_TEMPERATURE_K,
                                        reference_snr_linear,
                                        su_mimo_effective_snr_db,
                                        wideband_noise_power_w)

DF_HZ = 78125.0
NF_DB = 7.0
P_DBM = 20.0


def ref_snr_for(tx_dbm, wb_loss_db, n_sc, df=DF_HZ, nf=NF_DB):
    """Independent recomputation of the wideband reference SNR [linear]."""
    b = n_sc * df
    p_rx = 10.0 ** ((tx_dbm - wb_loss_db - 30.0) / 10.0)
    noise = BOLTZMANN_J_PER_K * 290.0 * (10.0 ** (nf / 10.0)) * b
    return p_rx / noise


class TestConstants:
    def test_boltzmann_matches_ns3(self):
        # ns-3.40 InterferenceHelper value kept by wifi-link-budget.cc
        assert BOLTZMANN_J_PER_K == 1.3803e-23
        assert NOISE_TEMPERATURE_K == 290.0  # ns-3 WIFI_NOISE_TEMPERATURE_K

    def test_wideband_noise_known_value(self):
        expected = 1.3803e-23 * 290.0 * 10 ** 0.7 * (3072 * 78125.0)
        assert wideband_noise_power_w(3072 * 78125.0, NF_DB) == pytest.approx(
            expected, rel=1e-12)

    def test_reference_snr_known_value(self):
        # P_tx=20 dBm, wb_loss=58.41 dB, B=240 MHz, NF=7 dB -> hand recomputation
        r = reference_snr_linear(20.0, 58.41, 3072 * 78125.0, NF_DB)
        assert r == pytest.approx(ref_snr_for(20.0, 58.41, 3072), rel=1e-12)
        # sanity: this is the demo4 AP->STA link budget, ~44-45 dB (physical)
        assert 40.0 < 10 * math.log10(r) < 50.0


class TestSingleStreamIdentity:
    """n_rx=n_tx=1: normalized channel has unit gain -> sinr == referenceSnr,
    so snr_eff_db == reference_snr_db and MI == log2(1+referenceSnr)."""

    def test_1x1_matches_reference_snr(self):
        h = np.array([[[0.3 - 0.4j]]])  # [n_rx=1, n_tx=1, n_sc=1], |h|^2=0.25
        r = su_mimo_effective_snr_db(h, DF_HZ, P_DBM, NF_DB)
        wb = -10.0 * math.log10(0.25)
        rs = ref_snr_for(P_DBM, wb, 1)
        assert r["wb_loss_db"] == pytest.approx(wb, abs=1e-12)
        assert r["reference_snr_db"] == pytest.approx(10 * math.log10(rs), abs=1e-9)
        # 1x1 MMSE on a unit-gain channel: sinr == streamSnr == referenceSnr
        assert r["snr_eff_db"] == pytest.approx(10 * math.log10(rs), abs=1e-9)
        assert r["mi_bps_hz"] == pytest.approx(math.log2(1.0 + rs), abs=1e-9)
        assert r["min_channel_rank"] == 1

    def test_1x1_scale_invariant_snr_tracks_power(self):
        # scaling h changes wb_loss (hence referenceSnr) but not h_norm; the
        # reported snr_eff_db must equal the reference SNR for any scale.
        for scale in (0.01, 1.0, 100.0):
            h = np.array([[[scale]]])
            r = su_mimo_effective_snr_db(h, DF_HZ, P_DBM, NF_DB)
            wb = -10.0 * math.log10(scale ** 2)
            assert r["snr_eff_db"] == pytest.approx(
                10 * math.log10(ref_snr_for(P_DBM, wb, 1)), abs=1e-9)


class TestTwoByTwoIdentity:
    """n_rx=n_tx=2 with H = I_2: both streams see sinr == referenceSnr, so the
    mean per-stream effective SNR equals the reference SNR and the total MI is
    2*log2(1+referenceSnr) (no extra multiplexing bonus on snr_eff_db)."""

    def test_2x2_identity(self):
        h = np.eye(2, dtype=complex)[:, :, None]  # [2, 2, 1]
        r = su_mimo_effective_snr_db(h, DF_HZ, P_DBM, NF_DB)
        mean_power = float(np.mean(np.abs(h) ** 2))  # 0.5
        wb = -10.0 * math.log10(mean_power)
        rs = ref_snr_for(P_DBM, wb, 1)
        assert r["wb_loss_db"] == pytest.approx(wb, abs=1e-12)
        # mean over streams of effective SINR == referenceSnr
        assert r["snr_eff_db"] == pytest.approx(10 * math.log10(rs), abs=1e-9)
        assert r["mi_bps_hz"] == pytest.approx(2.0 * math.log2(1.0 + rs), abs=1e-9)
        assert r["min_channel_rank"] == 2
        # both streams identical
        assert r["per_stream_snr_db"][0] == pytest.approx(r["per_stream_snr_db"][1],
                                                           abs=1e-9)

    def test_2x2_random_finite_and_rank(self):
        rng = np.random.default_rng(7)
        h = (rng.normal(size=(2, 2, 16)) + 1j * rng.normal(size=(2, 2, 16)))
        r = su_mimo_effective_snr_db(h, DF_HZ, P_DBM, NF_DB)
        assert r["note"] is None
        assert r["snr_eff_db"] is not None and math.isfinite(r["snr_eff_db"])
        assert r["mi_bps_hz"] is not None and r["mi_bps_hz"] >= 0.0
        assert 1 <= r["min_channel_rank"] <= 2
        assert len(r["per_stream_snr_db"]) == 2

    def test_2x2_rank1_channel(self):
        # h with identical columns -> rank(h^H h) == 1 on every subcarrier
        rng = np.random.default_rng(3)
        col = (rng.normal(size=(2, 1)) + 1j * rng.normal(size=(2, 1)))
        h = np.concatenate([col, col], axis=1)  # [2, 2, n_sc] with equal columns
        h = np.repeat(h[:, :, None], 4, axis=2)
        r = su_mimo_effective_snr_db(h, DF_HZ, P_DBM, NF_DB)
        assert r["min_channel_rank"] == 1


class TestAveragingAndMonotonicity:
    def test_mean_over_subcarriers_1x1(self):
        # 1x1: sinr_sc == streamSnr*|h_norm,sc|^2; effective SNR is the
        # expm1-compression of the per-subcarrier log1p mean.
        h = np.zeros((1, 1, 3), complex)
        h[0, 0, 0] = 1.0
        h[0, 0, 1] = 2.0
        h[0, 0, 2] = 0.5
        r = su_mimo_effective_snr_db(h, DF_HZ, P_DBM, NF_DB)
        mean_power = float(np.mean(np.abs(h) ** 2))  # (1+4+0.25)/3
        wb = -10.0 * math.log10(mean_power)
        rs = ref_snr_for(P_DBM, wb, 3)
        # 1x1 MMSE on the normalized channel: sinr_sc == referenceSnr * p_sc
        p = np.abs(h[0, 0]) ** 2 / mean_power
        mi_nat = float(np.mean(np.log1p(rs * p)))  # mean_sc log1p(sinr)
        # spectral efficiency = mean_sc log2(1+sinr) = mi_nat / ln 2
        assert r["mi_bps_hz"] == pytest.approx(mi_nat / math.log(2.0), abs=1e-9)
        # effective SNR = expm1 of the MI-preserving compression
        eff = math.expm1(mi_nat)
        assert r["snr_eff_db"] == pytest.approx(10 * math.log10(eff), abs=1e-9)

    def test_stronger_channel_higher_snr(self):
        rng = np.random.default_rng(11)
        base = (rng.normal(size=(2, 2, 32)) + 1j * rng.normal(size=(2, 2, 32)))
        weak = su_mimo_effective_snr_db(base * 1e-3, DF_HZ, P_DBM, NF_DB)
        strong = su_mimo_effective_snr_db(base * 1e3, DF_HZ, P_DBM, NF_DB)
        # normalization removes the scale from h_norm, but wb_loss (hence
        # referenceSnr) grows by 10*log10((1e3/1e-3)^2) = 120 dB
        assert strong["snr_eff_db"] > weak["snr_eff_db"]
        assert strong["reference_snr_db"] - weak["reference_snr_db"] == pytest.approx(
            120.0, abs=1e-6)


class TestFailSoft:
    def test_zero_channel_is_soft(self):
        r = su_mimo_effective_snr_db(np.zeros((1, 2, 4), complex), DF_HZ, P_DBM, NF_DB)
        assert r["snr_eff_db"] is None
        assert r["note"] is not None

    def test_wrong_ndim_is_soft(self):
        r = su_mimo_effective_snr_db(np.zeros((2, 2), complex), DF_HZ, P_DBM, NF_DB)
        assert r["snr_eff_db"] is None
        assert "shape" in r["note"]

    def test_non_finite_is_soft(self):
        h = np.ones((1, 1, 2), complex)
        h[0, 0, 1] = np.nan
        r = su_mimo_effective_snr_db(h, DF_HZ, P_DBM, NF_DB)
        assert r["snr_eff_db"] is None
        assert "non-finite" in r["note"]

    def test_bad_spacing_is_soft(self):
        r = su_mimo_effective_snr_db(np.ones((1, 1, 2), complex), 0.0, P_DBM, NF_DB)
        assert r["snr_eff_db"] is None
        assert r["note"] is not None

    def test_empty_dims_is_soft(self):
        r = su_mimo_effective_snr_db(np.zeros((1, 2, 0), complex), DF_HZ, P_DBM, NF_DB)
        assert r["snr_eff_db"] is None
        assert r["note"] is not None