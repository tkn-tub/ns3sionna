#!/usr/bin/env python3
#
# Copyright (c) 2026 Zubow
#
# SPDX-License-Identifier: GPL-2.0-only
#
# Author: zubow@tkn.tu-berlin.de
"""Stage-2 analysis: micro-Doppler on the ns-3 packet-CSI stream (200 pkt/s).

Post-processing of the artifacts written by ``examples/example-sionna-
sensing-mobile.cc`` with the Stage-2 flags (``--echoIntervalMs=5`` = 200
pkt/s, ``--caching=false``, controlled straight-line STA via
``--staDirectionDeg``, walk-animation passive scatterer).  Unlike the
Sionna-only Stage-1 gate (``tools/t15_doppler_gate.py``) the channel here
comes from the ns-3 PHY/stack: one full OFDM CFR per received packet,
dumped as 3072 subcarrier values plus a trailing ``1+0j`` sentinel that
the legacy-SISO path appends (``sionna-spectrum-propagation-loss-model.cc``
legacySiso branch).

Checks and figures:

  1. **Duplicate-CFR check** — with caching disabled (or Tc < packet
     interval) no two consecutive packets may carry an identical CFR;
     identical neighbours would indicate the propagation cache serving
     stale samples inside the coherence-time window.  A short startup
     burst (association / first retraces at near-identical sim time) is
     reported separately.
  2. **Micro-Doppler spectrogram** — clutter-removed single-subcarrier
     time series (subcarrier with the largest mean |H|, i.e. the
     LoS-dominated one; every subcarrier carries the same Doppler
     structure), Hann-STFT, in the sionna_walk reference visual style
     (shared helpers/constants from ``tools/t15_plot_results.py``).
  3. **Analytic Doppler references** — (a) the LoS path-length rate of
     the moving STA (straight line, known speed) and (b) the analytic
     single-bounce STA->human->AP Doppler from the recorded STA positions
     and the server ground-truth human trajectory (``NS3SIONNA_PASSIVE_GT_CSV``).

**Caveat (run1 finding, code-verified):** the server computes the CFR with
``paths.cfr(..., normalize_delays=True)`` (``ns3sionna_server.py``), which
anchors the first-arriving path (the LoS) at tau=0 for every request.  The
absolute LoS phase rotation — i.e. the LoS Doppler — is therefore NOT
present in the dumped per-packet CFR (measured: smoothed phase slope
0.00 Hz, flat |H| across subcarriers).  Only the *differential* phase of
the non-LoS paths survives, so the spectrogram's AC dynamics correspond to
differential Doppler relative to the LoS-anchored reference, and the
analytic curves below are absolute-frequency references, not exact
predictions of the observed peak positions.

Usage::

    python3 tools/t16_packet_csi_analysis.py <run_dir> --gt <passive_ground_truth.csv>

``<run_dir>`` must contain ``example-sionna-sensing-mobile.csv``,
``example-sionna-sensing-mobile-time-pos.csv``.  Writes
``t16_spectrogram_<name>.png`` and ``t16_result.json`` next to the inputs
(or into ``--out``).
"""

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib
import matplotlib.pyplot as plt
from t15_plot_results import (SPECTRO_BG_HEX, SPECTRO_FG, SPECTRO_LABEL,
                              SPECTRO_SPINE, SPECTRO_TICK, SPECTRO_FOOT,
                              stft)

CSI_FNAME = "example-sionna-sensing-mobile.csv"
POS_FNAME = "example-sionna-sensing-mobile-time-pos.csv"
C_LIGHT = 299792458.0
FC_HZ = 5.21e9          # wifi channel 42
LAMBDA = C_LIGHT / FC_HZ


def parse_csi_blocks(path):
    """Read the per-subcarrier CFR dump into an (N, nsc+1) complex array.

    The dump writes one complex value per line; each packet block ends
    with the legacy-SISO sentinel ``1+0j`` (3072 subcarriers + 1).
    """
    with open(path) as fh:
        vals = [complex(line.strip()) for line in fh if line.strip()]
    if not vals:
        raise ValueError("empty CSI dump")
    # Block size from the sentinel cadence: every block ends with the 1+0j
    # sentinel, so sentinels sit at stride-1, 2*stride-1, ...
    sent = [i for i, v in enumerate(vals) if v == complex(1.0, 0.0)]
    if not sent:
        raise ValueError("no 1+0j sentinel found; unexpected CSV layout")
    stride = sent[0] + 1
    expected = list(range(stride - 1, len(vals), stride))
    if sent != expected:
        raise ValueError("sentinel cadence inconsistent with stride %d" % stride)
    n_blk = len(vals) // stride
    if n_blk * stride != len(vals):
        raise ValueError("value count not a multiple of the block stride")
    arr = np.asarray(vals, dtype=complex).reshape(n_blk, stride)
    return arr[:, :-1]


def parse_pos(path):
    t, x, y, z = [], [], [], []
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            c = line.split(",")
            t.append(float(c[0])); x.append(float(c[1]))
            y.append(float(c[2])); z.append(float(c[3]))
    return (np.asarray(t), np.asarray(x), np.asarray(y), np.asarray(z))


def parse_gt(path):
    """Server passive ground truth: t_ns, id, x, y, z, vx, vy, vz."""
    ts, xs, ys, zs = [], [], [], []
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            c = line.split(",")
            try:
                t0 = float(c[0])
            except ValueError:
                continue  # header row
            ts.append(t0 * 1e-9); xs.append(float(c[2]))
            ys.append(float(c[3])); zs.append(float(c[4]))
    return (np.asarray(ts), np.asarray(xs), np.asarray(ys), np.asarray(zs))


def duplicate_report(h):
    """Identical consecutive blocks (cache duplicates) and near-identical ones."""
    if len(h) < 2:
        return [], []
    d = np.max(np.abs(np.diff(h, axis=0)), axis=1)
    exact = list(np.flatnonzero(d == 0.0) + 1)
    near = list(np.flatnonzero((d > 0.0) & (d < 1e-9)) + 1)
    return exact, near


def analyze(run_dir, out_dir=None, gt=None, ap=(1.0, 2.0, 1.0),
            stft_window=0.5, stft_hop=0.05, ylim=(-90.0, 0.0)):
    """Analyse one ns-3 sensing-example CSV trace; write spectrogram + JSON.

    Reads ``example-sionna-sensing-mobile.csv`` (per-packet CFR blocks) and
    ``example-sionna-sensing-mobile-time-pos.csv`` from ``run_dir``, trims the
    startup burst, drops sim-time duplicate frames, resamples the complex CFR
    onto the median cluster gap, selects the LoS-dominated subcarrier, removes
    clutter and builds the STFT micro-Doppler spectrogram in the
    ``human-mesh/sionna_walk`` reference style, overlaid with the analytic
    f_D LoS / single-bounce / differential references.  Returns
    ``(result, png_path)``.  Exposed as a module function so the
    ``example-sionna-sensing-mobile-micro-doppler`` example and this tool's
    CLI share one analysis implementation.
    """
    out_dir = out_dir or run_dir
    os.makedirs(out_dir, exist_ok=True)
    name = os.path.basename(os.path.normpath(run_dir))

    h = parse_csi_blocks(os.path.join(run_dir, CSI_FNAME))
    t, px, py, pz = parse_pos(os.path.join(run_dir, POS_FNAME))
    if len(t) != len(h):
        raise ValueError("time-pos rows (%d) != CSI blocks (%d)" % (len(t), len(h)))
    dt = np.diff(t)
    burst = int(np.sum(dt < 1e-3)) if len(dt) else 0
    # Trim the association/startup cluster: the first packets are sent at
    # near-identical sim time (sub-ms diffs) and carry identical CFRs; they
    # would corrupt both the duplicate statistics and the gradient-based
    # analytic references.
    i0 = int(np.argmax(t - t[0] > 1e-3)) if len(t) else 0
    dropped = i0
    h, t, px, py, pz = h[i0:], t[i0:], px[i0:], py[i0:], pz[i0:]
    dt = np.diff(t)

    # duplicate check on the raw (trimmed) stream — cache-staleness witness
    exact, near = duplicate_report(h)

    # Run-2 finding: ns-3 sometimes transmits the same echo request several
    # times at one sim instant (duplicate frames on the air interface, same
    # payload and timestamp; the CFR is identical because the server state
    # depends only on sim time).  Cluster rows by sim time (gap > 2 ms starts
    # a new cluster), keep the first row per cluster, and verify the dropped
    # rows really are duplicates.
    keep = np.r_[0, np.flatnonzero(np.diff(t) > 2e-3) + 1] if len(t) else np.arange(0)
    n_dupes = len(t) - len(keep)
    dupe_max_absdiff = 0.0
    if n_dupes:
        cid = np.cumsum(np.r_[0, (np.diff(t) > 2e-3).astype(int)])
        for c in np.unique(cid):
            rows = np.flatnonzero(cid == c)
            if len(rows) > 1:
                dupe_max_absdiff = max(dupe_max_absdiff,
                                       float(np.max(np.abs(h[rows] - h[rows[0]]))))
    h, t, px, py, pz = h[keep], t[keep], px[keep], py[keep], pz[keep]

    # Uniform resampling: the STFT and the analytic gradients assume uniform
    # sampling, but the deduplicated cluster grid has irregular gaps (backlog
    # bursts leave empty slots).  Resample the complex CFR linearly onto the
    # median-cluster-gap grid; for an already-uniform grid (run1) this is the
    # identity.
    gaps = np.diff(t)
    grid_dt = float(np.median(gaps)) if len(gaps) else float("nan")
    tg = np.arange(t[0], t[-1] + 0.5 * grid_dt, grid_dt)
    pxr = np.interp(tg, t, px)
    pyr = np.interp(tg, t, py)
    pzr = np.interp(tg, t, pz)
    hr = np.empty((len(tg), h.shape[1]), dtype=complex)
    for k in range(h.shape[1]):
        col = h[:, k]
        hr[:, k] = np.interp(tg, t, col.real) + 1j * np.interp(tg, t, col.imag)
    h, t, px, py, pz = hr, tg, pxr, pyr, pzr
    fs = 1.0 / grid_dt if grid_dt == grid_dt and grid_dt > 0 else float("nan")

    # subcarrier selection: largest mean |H| over packets (LoS-dominated);
    # every subcarrier carries the same time-Doppler structure.
    mean_mag = np.mean(np.abs(h), axis=0)
    sc = int(np.argmax(mean_mag))
    h_series = h[:, sc]

    # analytic references on the packet grid
    ap = np.asarray(ap)
    los_len = np.hypot(px - ap[0], py - ap[1], pz - ap[2])
    f_los = -np.gradient(los_len, t) / LAMBDA          # receding -> negative

    if gt is not None:
        gt_path = gt
    else:
        gt_path = os.path.join(run_dir, "passive_ground_truth.csv")
        if not os.path.exists(gt_path):
            gt_path = os.path.join(run_dir, "..", "passive_ground_truth.csv")
    f_human = None
    if os.path.exists(gt_path):
        gt_t, gx, gy, gz = parse_gt(gt_path)
        hx = np.interp(t, gt_t, gx)
        hy = np.interp(t, gt_t, gy)
        hz = np.interp(t, gt_t, gz)
        path_h = np.hypot(px - hx, py - hy, pz - hz) + np.hypot(hx - ap[0], hy - ap[1], hz - ap[2])
        f_human = -np.gradient(path_h, t) / LAMBDA
        # Differential Doppler of the bounce relative to the LoS-anchored
        # reference: the server normalizes path delays to the first path
        # (paths.cfr normalize_delays=True), so the CFR phase carries only
        # RELATIVE delay changes — this is the analytic counterpart of what
        # the spectrogram can show.
        f_diff = f_human - f_los
    else:
        f_diff = None

    # clutter-removed STFT spectrogram, sionna_walk reference style.
    # stft() returns window-center times relative to the series start; the
    # analytic references live on absolute sim time, so shift onto t[0].
    h_ac = h_series - np.mean(h_series)
    freqs, times, S = stft(h_ac, fs, stft_window, stft_hop)
    times = times + t[0]
    col_max = S.max(axis=0)
    col_max[col_max <= 0] = 1.0
    S = S / col_max[None, :]
    Sp = np.pad(S, ((1, 1), (0, 0)), mode="edge")
    S = 0.25 * Sp[:-2] + 0.5 * Sp[1:-1] + 0.25 * Sp[2:]
    S_db = 10.0 * np.log10(np.clip(S, 1e-5, 1.0))
    sel = (freqs >= ylim[0]) & (freqs <= ylim[1])
    S_db = S_db[sel]
    win_eff = min(int(round(stft_window * fs)), len(h_ac)) / fs
    x0, x1 = times[0] - 0.5 * win_eff, times[-1] + 0.5 * win_eff

    fig, ax = plt.subplots(figsize=(13.0, 6.4), dpi=150)
    fig.patch.set_facecolor(SPECTRO_BG_HEX)
    ax.set_facecolor(SPECTRO_BG_HEX)
    im = ax.imshow(S_db, extent=[x0, x1, freqs[sel][0], freqs[sel][-1]],
                   origin="lower", aspect="auto", cmap="turbo",
                   vmin=-45.0, vmax=0.0, interpolation="bilinear")
    ax.plot(t, f_los, color=SPECTRO_FG, lw=1.6, ls="--",
            label="f_D LoS (STA-Bewegung, analytisch)")
    if f_human is not None:
        ax.plot(t, f_human, color="#ffd166", lw=1.4, ls="-.",
                label="f_D Single-Bounce STA→Mensch→AP (analytisch, GT)")
    if f_diff is not None:
        ax.plot(t, f_diff, color="#7adcf0", lw=1.4, ls=":",
                label="f_D Differential (Bounce − LoS; CFR-Phase ist LoS-verankert)")
    cbar = fig.colorbar(im, ax=ax, pad=0.012)
    cbar.set_label("Intensität [dB rel. Fenster-Maximum]", color=SPECTRO_LABEL, fontsize=11)
    cbar.ax.tick_params(colors=SPECTRO_TICK, labelsize=9.5)
    cbar.outline.set_edgecolor(SPECTRO_SPINE)
    ax.set_title("Micro-Doppler-Spektrogramm · ns-3 Packet-CSI-Strom · %.0f Hz eff. · "
                 "5,2 GHz (Preset 2, caching aus)" % fs,
                 color=SPECTRO_FG, fontsize=14, pad=12)
    ax.set_xlabel("Zeit [s]", color=SPECTRO_LABEL, fontsize=12)
    ax.set_ylabel("Doppler-Frequenz [Hz]", color=SPECTRO_LABEL, fontsize=12)
    ax.tick_params(colors=SPECTRO_TICK, labelsize=10)
    for spine in ax.spines.values():
        spine.set_color(SPECTRO_SPINE)
    ax.legend(loc="lower left", fontsize=9.5, frameon=True,
              facecolor=SPECTRO_BG_HEX, edgecolor=SPECTRO_SPINE,
              labelcolor=SPECTRO_LABEL)
    fig.text(0.012, 0.012,
             "Basis: Einzelton-Zeitserie (Subträger %d mit maximalem mean |H|) aus ns-3-CFR-pro-Packet · "
             "Clutter-Removing · Hann %.2f s / Hop %.2f s · Referenzen analytisch aus "
             "time-pos + passiver GT · Hinweis: Server verankert die CFR-Phase an den ersten "
             "Pfad (normalize_delays=True) — absolute LoS-Doppler-Rotation ist im Packet-CFR "
             "nicht enthalten, messbar ist Differential-Doppler"
             % (sc, stft_window, stft_hop),
             color=SPECTRO_FOOT, fontsize=8.2)
    fig.tight_layout(rect=(0, 0.035, 1, 1))
    png = os.path.join(out_dir, "t16_spectrogram_%s.png" % name)
    fig.savefig(png, facecolor=SPECTRO_BG_HEX, dpi=150)
    plt.close(fig)

    # centroid of the clutter-removed series (Stage-1 estimator, single window)
    spec_mag = np.abs(np.fft.fftshift(np.fft.fft(h_ac * np.hanning(len(h_ac)),
                                                  8 * len(h_ac))))
    fr = np.fft.fftshift(np.fft.fftfreq(8 * len(h_ac), 1.0 / fs))
    centroid = float(np.sum(fr * spec_mag) / np.sum(spec_mag))

    result = {
        "run": run_dir,
        "packets": int(len(h)),
        "subcarriers": int(h.shape[1]),
        "fs_hz": float(fs),
        "sim_time_s": [float(t[0]), float(t[-1])],
        "startup_burst_packets": burst,
        "startup_packets_trimmed": dropped,
        "duplicate_blocks_exact": [int(i) for i in exact],
        "duplicate_blocks_near": [int(i) for i in near],
        "sim_time_duplicate_rows_dropped": int(n_dupes),
        "sim_time_duplicate_max_absdiff": dupe_max_absdiff,
        "resampled_grid": {"dt_s": grid_dt, "slots": int(len(tg)),
                           "note": "complex-linear resample onto the median "
                                   "sim-time-cluster gap; identity for a uniform grid"},
        "selected_subcarrier": sc,
        "selected_mean_mag_db": float(20 * np.log10(mean_mag[sc])),
        "centroid_hz": centroid,
        "f_los_hz": [float(np.min(f_los)), float(np.max(f_los))],
        "f_human_hz": ([float(np.min(f_human)), float(np.max(f_human))]
                       if f_human is not None else None),
        "f_diff_hz": ([float(np.min(f_diff)), float(np.max(f_diff))]
                      if f_diff is not None else None),
        "cfr_phase_reference": "LoS-anchored (server paths.cfr normalize_delays=True); "
                               "absolute LoS Doppler is NOT in the per-packet CFR",
        "png": png,
    }
    with open(os.path.join(out_dir, "t16_result.json"), "w") as fh:
        json.dump(result, fh, indent=2)
    return result, png


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("run_dir", help="directory with the example CSVs")
    p.add_argument("--gt", default=None,
                   help="passive ground-truth CSV (default: <run_dir>/../passive_ground_truth.csv)")
    p.add_argument("--ap", type=float, nargs=3, default=(1.0, 2.0, 1.0),
                   metavar=("X", "Y", "Z"), help="static AP position [m]")
    p.add_argument("--out", default=None, help="output directory (default: run_dir)")
    p.add_argument("--stft-window", type=float, default=0.5)
    p.add_argument("--stft-hop", type=float, default=0.05)
    p.add_argument("--ylim", type=float, nargs=2, default=(-90.0, 0.0))
    args = p.parse_args()
    result, png = analyze(args.run_dir, out_dir=args.out, gt=args.gt,
                          ap=tuple(args.ap), stft_window=args.stft_window,
                          stft_hop=args.stft_hop, ylim=tuple(args.ylim))
    print(json.dumps(result, indent=2))
    print("wrote %s" % png)
    return 0


if __name__ == "__main__":
    sys.exit(main())