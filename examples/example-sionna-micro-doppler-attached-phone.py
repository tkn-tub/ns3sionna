#!/usr/bin/env python3
#
# Copyright (c) 2026 Zubow
#
# SPDX-License-Identifier: GPL-2.0-only
#
# Author: zubow@tkn.tu-berlin.de
"""Micro-Doppler spectrogram of a phone attached to a walking human (ns-3 packet CSI).

End of the device-free-localization *coupling* example chain.  The scenario
(``examples/example-sionna-micro-doppler-attached-phone.cc``) has a static AP
(TX) sounding the channel and a smartphone (STA/RX) that is *attached* to a
passive walking human mesh: the server co-moves the phone with the human
(``parent_pos + R_z(heading)*offset``) before every CSI request, so the phone
has no independent ns-3 mobility.  The AP sends one echo packet every 5 ms
(200 pkt/s); the phone dumps the per-packet CFR into
``example-sionna-micro-doppler-attached-phone.csv`` (plus a time-pos CSV whose
position columns track the server-fed-back ns-3 position -- the authoritative
co-moving trajectory, including velocity, is the server ground truth).

This script analyses that trace:

  1. startup-burst trim, sim-time duplicate removal, complex-linear resample
     onto the median cluster gap (shared with the sensing-mobile tool);
  2. LoS-dominated subcarrier selection, clutter removal, Hann-STFT
     micro-Doppler spectrogram in the ``human-mesh/sionna_walk`` reference
     style;
  3. analytic Doppler references from the server ground-truth CSV
     (``passive_ground_truth.csv``), which records *both* the passive human
     (id >= 1e6) and the attached phone (radio-node id < 1e6):
       - f_D LoS      : AP<->phone path-length rate (the phone's bulk motion),
       - f_D bounce   : analytic AP->human->phone single bounce,
       - f_D diff     : bounce - LoS, the differential the CFR phase actually
                        carries (the server anchors the CFR phase to the first
                        path, ``normalize_delays=True``, so the absolute LoS
                        rotation is not in the per-packet CFR).

Because the phone is rigidly attached to the human, the bulk motion largely
cancels in the differential; the spectrogram's AC content is dominated by the
rotating attachment offset at path corners and by the walk-animation gait
modulating the near-field scatter.

Usage::

    ./examples/example-sionna-micro-doppler-attached-phone.sh      # ns-3 run + plot
    SKIP_NS3=1 python3 examples/example-sionna-micro-doppler-attached-phone.py \
        <run_dir> --show                          # plot an existing trace

``<run_dir>`` is the directory the ns-3 example wrote its CSVs into.  Only
numpy and matplotlib are required for this step (no sionna, no ns-3 build).
"""

import argparse
import json
import os
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO = os.path.dirname(_HERE)
# Reuse the sensing-mobile analysis primitives (CSV parsing, STFT, plot style)
# as a module -- single source of truth.
sys.path.insert(0, os.path.join(_REPO, "tools"))

import t16_packet_csi_analysis as t16  # noqa: E402  (path set above)
from t15_plot_results import (SPECTRO_BG_HEX, SPECTRO_FG, SPECTRO_LABEL,  # noqa: E402
                              SPECTRO_SPINE, SPECTRO_TICK, SPECTRO_FOOT, stft)
import matplotlib  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

CSI_FNAME = "example-sionna-micro-doppler-attached-phone.csv"
POS_FNAME = "example-sionna-micro-doppler-attached-phone-time-pos.csv"
PASSIVE_ID_MIN = 1_000_000  # passive-object id range (server convention)


def parse_gt_split(path):
    """Split the passive ground-truth CSV by node id.

    The server writes one row per (request, moved entity): the passive human
    (id >= PASSIVE_ID_MIN) and every attached radio node (id < PASSIVE_ID_MIN,
    e.g. the phone).  Returns ``(human, phone)`` where each is a dict with
    ``t`` (seconds), ``x``, ``y``, ``z`` arrays.  Either may be empty.
    """
    buckets = {"passive": {"t": [], "x": [], "y": [], "z": []},
               "radio": {"t": [], "x": [], "y": [], "z": []}}
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            c = line.split(",")
            try:
                t0 = float(c[0])
                nid = int(float(c[1]))
            except ValueError:
                continue  # header row
            bucket = buckets["passive"] if nid >= PASSIVE_ID_MIN else buckets["radio"]
            bucket["t"].append(t0 * 1e-9)
            bucket["x"].append(float(c[2]))
            bucket["y"].append(float(c[3]))
            bucket["z"].append(float(c[4]))

    def pack(d):
        return {k: np.asarray(v) for k, v in d.items()}

    return pack(buckets["passive"]), pack(buckets["radio"])


def _interp_xyz(t_query, traj):
    """Linearly interpolate a GT trajectory onto the packet time grid."""
    if traj["t"].size == 0:
        return None
    return (np.interp(t_query, traj["t"], traj["x"]),
            np.interp(t_query, traj["t"], traj["y"]),
            np.interp(t_query, traj["t"], traj["z"]))


def analyze(run_dir, out_dir=None, gt=None, ap=(1.0, 2.0, 1.0),
            stft_window=0.5, stft_hop=0.05, ylim=(-90.0, 0.0)):
    """Analyse one attached-phone ns-3 CSV trace; write spectrogram + JSON.

    Returns ``(result, png_path)``.
    """
    out_dir = out_dir or run_dir
    os.makedirs(out_dir, exist_ok=True)
    name = os.path.basename(os.path.normpath(run_dir))

    # --- packet CFR stream + timestamps -----------------------------------
    h = t16.parse_csi_blocks(os.path.join(run_dir, CSI_FNAME))
    t, _px, _py, _pz = t16.parse_pos(os.path.join(run_dir, POS_FNAME))
    if len(t) != len(h):
        raise ValueError("time-pos rows (%d) != CSI blocks (%d)" % (len(t), len(h)))

    # Trim the association/startup cluster (near-identical sim times, identical
    # CFRs) -- shared logic with the sensing-mobile analysis.
    i0 = int(np.argmax(t - t[0] > 1e-3)) if len(t) else 0
    dropped = i0
    h, t = h[i0:], t[i0:]

    # Duplicate-CFR statistics on the raw trimmed stream (cache witness).
    exact, near = t16.duplicate_report(h)

    # Cluster rows by sim time (gap > 2 ms starts a new cluster), keep the first
    # row per cluster; ns-3 sometimes transmits the same echo request several
    # times at one sim instant.
    keep = np.r_[0, np.flatnonzero(np.diff(t) > 2e-3) + 1] if len(t) else np.arange(0)
    n_dupes = len(t) - len(keep)
    h, t = h[keep], t[keep]

    # Uniform resample onto the median cluster-gap grid (STFT + gradients need
    # uniform sampling; identity for an already-uniform grid).
    gaps = np.diff(t)
    grid_dt = float(np.median(gaps)) if len(gaps) else float("nan")
    tg = np.arange(t[0], t[-1] + 0.5 * grid_dt, grid_dt)
    hr = np.empty((len(tg), h.shape[1]), dtype=complex)
    for k in range(h.shape[1]):
        col = h[:, k]
        hr[:, k] = np.interp(tg, t, col.real) + 1j * np.interp(tg, t, col.imag)
    h, t = hr, tg
    fs = 1.0 / grid_dt if grid_dt == grid_dt and grid_dt > 0 else float("nan")

    # LoS-dominated subcarrier (largest mean |H|); every subcarrier carries the
    # same time-Doppler structure.
    mean_mag = np.mean(np.abs(h), axis=0)
    sc = int(np.argmax(mean_mag))
    h_series = h[:, sc]

    # --- analytic references from the server ground truth ------------------
    if gt is not None:
        gt_path = gt
    else:
        gt_path = os.path.join(run_dir, "passive_ground_truth.csv")
        if not os.path.exists(gt_path):
            gt_path = os.path.join(run_dir, "..", "passive_ground_truth.csv")

    human = phone = None
    f_los = f_human = f_diff = None
    if os.path.exists(gt_path):
        human, phone = parse_gt_split(gt_path)
        apv = np.asarray(ap, dtype=float)
        phone_xyz = _interp_xyz(t, phone) if phone["t"].size else None
        human_xyz = _interp_xyz(t, human) if human["t"].size else None
        if phone_xyz is not None:
            px, py, pz = phone_xyz
            los_len = np.hypot(px - apv[0], py - apv[1], pz - apv[2])
            f_los = -np.gradient(los_len, t) / t16.LAMBDA  # receding -> negative
        if phone_xyz is not None and human_xyz is not None:
            hx, hy, hz = human_xyz
            px, py, pz = phone_xyz
            # Single bounce AP -> human -> phone (|human-phone| = |offset| is
            # constant for a rigid attachment, so this is the human's radial
            # rate plus a constant).
            path_h = (np.hypot(hx - apv[0], hy - apv[1], hz - apv[2])
                      + np.hypot(px - hx, py - hy, pz - hz))
            f_human = -np.gradient(path_h, t) / t16.LAMBDA
            if f_los is not None:
                f_diff = f_human - f_los

    # --- clutter-removed STFT spectrogram (sionna_walk reference style) ----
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
    if f_los is not None:
        ax.plot(t, f_los, color=SPECTRO_FG, lw=1.6, ls="--",
                label="f_D LoS AP↔Phone (Phone-Bewegung, analytisch, GT)")
    if f_human is not None:
        ax.plot(t, f_human, color="#ffd166", lw=1.4, ls="-.",
                label="f_D Single-Bounce AP→Mensch→Phone (analytisch, GT)")
    if f_diff is not None:
        ax.plot(t, f_diff, color="#7adcf0", lw=1.4, ls=":",
                label="f_D Differential (Bounce − LoS; CFR-Phase ist LoS-verankert)")
    cbar = fig.colorbar(im, ax=ax, pad=0.012)
    cbar.set_label("Intensität [dB rel. Fenster-Maximum]", color=SPECTRO_LABEL, fontsize=11)
    cbar.ax.tick_params(colors=SPECTRO_TICK, labelsize=9.5)
    cbar.outline.set_edgecolor(SPECTRO_SPINE)
    ax.set_title("Micro-Doppler-Spektrogramm · angekoppeltes Phone (STA/RX) + passiver Mensch · "
                 "%.0f Hz eff. · 5,2 GHz" % fs,
                 color=SPECTRO_FG, fontsize=13, pad=12)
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
             "Clutter-Removing · Hann %.2f s / Hop %.2f s · Referenzen aus server-seitiger GT (Mensch + "
             "angekoppeltes Phone) · Phone starr am Menschen gekoppelt: Bulk-Bewegung kaschiert im "
             "Differential, AC dominiert durch Offset-Rotation an Wegpunkten + Gang-Animation"
             % (sc, stft_window, stft_hop),
             color=SPECTRO_FOOT, fontsize=8.0)
    fig.tight_layout(rect=(0, 0.035, 1, 1))
    png = os.path.join(out_dir, "attached-phone_spectrogram_%s.png" % name)
    fig.savefig(png, facecolor=SPECTRO_BG_HEX, dpi=150)
    plt.close(fig)

    # Centroid of the clutter-removed series (single window).
    spec_mag = np.abs(np.fft.fftshift(np.fft.fft(h_ac * np.hanning(len(h_ac)),
                                                  8 * len(h_ac))))
    fr = np.fft.fftshift(np.fft.fftfreq(8 * len(h_ac), 1.0 / fs))
    centroid = float(np.sum(fr * spec_mag) / np.sum(spec_mag))

    def _rng(x):
        return [float(np.min(x)), float(np.max(x))] if x is not None else None

    result = {
        "run": run_dir,
        "packets": int(len(h)),
        "subcarriers": int(h.shape[1]),
        "fs_hz": float(fs),
        "sim_time_s": [float(t[0]), float(t[-1])],
        "startup_packets_trimmed": dropped,
        "duplicate_blocks_exact": [int(i) for i in exact],
        "duplicate_blocks_near": [int(i) for i in near],
        "sim_time_duplicate_rows_dropped": int(n_dupes),
        "resampled_grid": {"dt_s": grid_dt, "slots": int(len(tg))},
        "selected_subcarrier": sc,
        "selected_mean_mag_db": float(20 * np.log10(mean_mag[sc])),
        "centroid_hz": centroid,
        "gt_human_rows": int(human["t"].size) if human is not None else 0,
        "gt_phone_rows": int(phone["t"].size) if phone is not None else 0,
        "f_los_hz": _rng(f_los),
        "f_human_hz": _rng(f_human),
        "f_diff_hz": _rng(f_diff),
        "cfr_phase_reference": "LoS-anchored (server paths.cfr normalize_delays=True); "
                               "absolute LoS Doppler is NOT in the per-packet CFR",
        "png": png,
    }
    with open(os.path.join(out_dir, "attached-phone_result.json"), "w") as fh:
        json.dump(result, fh, indent=2)
    return result, png


def main():
    p = argparse.ArgumentParser(
        description="Read the ns-3 attached-phone example CSV trace and show the "
                    "micro-Doppler spectrogram of the coupled phone+human channel.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("run_dir",
                   help="directory with the ns-3 trace "
                        "(example-sionna-micro-doppler-attached-phone.csv + -time-pos.csv)")
    p.add_argument("--gt", default=None,
                   help="server ground-truth CSV (default: <run_dir>/"
                        "passive_ground_truth.csv or <run_dir>/..)")
    p.add_argument("--ap", type=float, nargs=3, default=(1.0, 2.0, 1.0),
                   metavar=("X", "Y", "Z"), help="static AP (TX) position [m]")
    p.add_argument("--out", default=None,
                   help="output directory for PNG/JSON (default: run_dir)")
    p.add_argument("--stft-window", type=float, default=0.5,
                   help="spectrogram STFT window [s]")
    p.add_argument("--stft-hop", type=float, default=0.05,
                   help="spectrogram STFT hop [s]")
    p.add_argument("--ylim", type=float, nargs=2, default=(-90.0, 0.0),
                   metavar=("LO", "HI"), help="spectrogram Doppler axis [Hz]")
    p.add_argument("--show", action="store_true",
                   help="open the spectrogram in a matplotlib window "
                        "(needs a display; headless runs must omit this)")
    args = p.parse_args()

    result, png = analyze(args.run_dir, out_dir=args.out, gt=args.gt,
                          ap=tuple(args.ap), stft_window=args.stft_window,
                          stft_hop=args.stft_hop, ylim=tuple(args.ylim))

    print("\nExample summary: %d packets at %.1f Hz effective, "
          "sim time %.3f-%.3f s, Doppler centroid %.2f Hz"
          % (result["packets"], result["fs_hz"], result["sim_time_s"][0],
             result["sim_time_s"][1], result["centroid_hz"]))
    print("GT rows: human=%d, attached phone=%d"
          % (result["gt_human_rows"], result["gt_phone_rows"]))
    print("Micro-Doppler spectrogram: %s" % png)

    if args.show:
        try:
            if matplotlib.get_backend().lower() == "agg":
                plt.switch_backend()  # interactive default
            img = plt.imread(png)
            plt.figure("micro-Doppler spectrogram (attached phone)")
            plt.imshow(img)
            plt.axis("off")
            plt.tight_layout()
            plt.show()
        except Exception as exc:  # headless environments
            print("--show unavailable (%s); open %s manually." % (exc, png))
    return 0


if __name__ == "__main__":
    sys.exit(main())