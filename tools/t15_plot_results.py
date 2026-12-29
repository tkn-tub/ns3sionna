#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Plot T1.5 Doppler-gate results from saved run directories.

Reads ``<run_dir>/t15_timeseries.npz`` (plus ``t15_result.json`` for
metadata) and writes, per run directory, a figure ``t15_plot.png`` with
three panels:

  1. time domain: |h(t)| with the scatterer x-position overlaid;
  2. spectrum: Hann-windowed, zero-padded FFT magnitude of the
     mean-removed CSI, with the analytic and native energy-weighted
     reference lines, the guard band, and the full-series centroid/peak
     markers (the exact FFT math of ``t15_doppler_gate.extract_doppler``);
  3. gate metric: per-window spectral centroid vs the per-window analytic
     and nativeE references, with the +/- gate threshold band around the
     run's gate reference and the median error / PASS-FAIL annotation.

Given several run directories, an additional ``t15_plot_compare.png``
overlays their spectra and per-window centroid trajectories.

Additionally, per run, a time/frequency heatmap (spectrogram, micro-Doppler
style: time on x, Doppler frequency on y, |STFT| in dB as color) is written
as ``t15_plot_spectrogram_<run_name>.png``.  It is computed on the
mean-removed (clutter-removed) complex CSI, so the static LoS clutter is
suppressed and the moving-scatterer signature -- including the gait
modulation of limb scatterers around the torso Doppler line -- is visible.
STFT window/hop and the frequency axis limits are configurable
(``--stft-window``, ``--stft-hop``, ``--ylim``).  The visual style (per-window
normalization to 0 dB, 3-tap binomial smoothing along Doppler, turbo colormap
on dark background, power-weighted <f_D> curve, gait-loop boundaries, German
labels) follows the reference implementation in
``human-mesh/sionna_walk/render_raytracing.py``; the data basis (STFT of the
single-tone CSI trace instead of a per-path Doppler histogram) differs and is
stated in the figure footnote.

The window/extraction math is imported from ``t15_doppler_gate`` so the
plots show exactly what the gate compared (same conventions, same
windows).  CPU-only; no ray tracing, no Sionna import.

Usage
-----
    python tools/t15_plot_results.py <run_dir> [<run_dir> ...] [--out DIR]

All PNGs are written to ``--out`` (default: the first run directory);
per-run figures are named ``t15_plot_<run_name>.png``.
"""

import argparse
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")          # headless-safe
import matplotlib.pyplot as plt
import numpy as np

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)
import t15_doppler_gate as gate   # noqa: E402  (shared extraction math)

C_ANALYTIC = "tab:green"
C_NATIVE = "tab:orange"
C_CENT = "black"
C_PEAK = "tab:purple"


def load_run(run_dir):
    """Load the timeseries npz + result json of one gate run."""
    npz_path = os.path.join(run_dir, "t15_timeseries.npz")
    if not os.path.isfile(npz_path):
        raise SystemExit("no t15_timeseries.npz in %s" % run_dir)
    with np.load(npz_path) as npz:
        data = {k: npz[k] for k in npz.files}
    meta = {}
    jpath = os.path.join(run_dir, "t15_result.json")
    if os.path.isfile(jpath):
        with open(jpath) as fh:
            meta = json.load(fh)
    return data, meta


def full_spectrum(h, fs, zero_pad=8):
    """Same FFT as t15_doppler_gate.extract_doppler (mean removal, Hann,
    zero padding) but returning the full (freqs, magnitude) curve."""
    n = len(h)
    h_ac = h - np.mean(h)
    window = np.hanning(n)
    n_fft = int(2 ** np.ceil(np.log2(zero_pad * n)))
    H = np.fft.fft(h_ac * window, n_fft)
    freqs = np.fft.fftfreq(n_fft, 1.0 / fs)
    return freqs, np.abs(H)


def windowed_estimates(data, params):
    """Per-window centroid + per-window references, aggregated exactly the
    way t15_doppler_gate.main does (same window bounds, same moving mask)."""
    h, fs = data["h"], float(data["fs"])
    analytic, native_e, n_human = data["analytic"], data["native_e"], data["n_human"]
    moving = n_human > 0
    window_s = float(params.get("window_s", 2.0))
    hop_s = params.get("hop_s") or None
    guard_hz = float(params.get("guard_hz", 5.0))
    win_est = gate.extract_doppler_windows(h, fs, window_s=window_s,
                                           hop_s=hop_s, guard_hz=guard_hz)
    bounds = gate._window_bounds(len(h), fs, window_s, hop_s)
    ref_an, ref_ne = [], []
    for start, end in bounds:
        sl = slice(start, end)
        m = moving[sl]
        ref_an.append(float(np.nanmean(analytic[sl][m])) if m.any() else np.nan)
        ref_ne.append(float(np.nanmean(native_e[sl][m])) if m.any() else np.nan)
    t_center = np.array([0.5 * (s + e) for s, e in bounds]) / fs
    return win_est, np.array(ref_an), np.array(ref_ne), t_center


def plot_run(run_dir, out_dir):
    name = os.path.basename(os.path.normpath(run_dir))
    data, meta = load_run(run_dir)
    h, fs = data["h"], float(data["fs"])
    n = len(h)
    t = np.arange(n) / fs
    params = meta.get("params", {})
    mode = params.get("scatterer", "?")
    gate_info = meta.get("gate", {})
    refs = meta.get("references_hz", {})
    ext = meta.get("extraction_full_series_hz", {})
    guard_hz = float(params.get("guard_hz", 5.0))
    gate_hz = float(gate_info.get("threshold_hz", 0.5))

    # references (prefer the json; fall back to nanmeans over the moving mask)
    moving = data["n_human"] > 0
    ref_an = float(refs.get("analytic", np.nanmean(data["analytic"][moving])))
    ref_ne = float(refs.get("native_energy_weighted",
                            np.nanmean(data["native_e"][moving])))
    gate_ref_name = gate_info.get("reference", "analytic" if mode != "mesh" else "nativeE")
    gate_ref = ref_ne if gate_ref_name == "nativeE" else ref_an

    win_est, ref_an_win, ref_ne_win, t_win = windowed_estimates(data, params)
    freqs, mag = full_spectrum(h, fs)

    fig, (ax1, ax2, ax3) = plt.subplots(
        3, 1, figsize=(11, 12), sharex=False,
        gridspec_kw={"height_ratios": [1.0, 1.2, 1.0]})
    fig.suptitle("T1.5 Doppler gate — %s (mode: %s)\n%s   median |err| = %.3f Hz "
                 "(gate < %.2f Hz)  →  %s"
                 % (name, mode,
                    "fs=%g Hz, duration=%.1f s, seed=%s"
                    % (fs, n / fs, params.get("seed", "?")),
                    float(gate_info.get("median_err_hz", np.nan)), gate_hz,
                    "PASS" if gate_info.get("pass") else "FAIL"),
                 fontsize=12)

    # ---- panel 1: time domain ----
    ax1.plot(t, np.abs(h), color="tab:blue", lw=0.9, label="|h(t)|")
    ax1.set_ylabel("|h(t)|")
    ax1.set_xlabel("t [s]")
    ax1.grid(alpha=0.3)
    ax1b = ax1.twinx()
    ax1b.plot(t, data["positions"][:, 0], color="0.5", ls="--", lw=1.0,
              label="scatterer x")
    ax1b.set_ylabel("scatterer x [m]", color="0.4")
    ax1b.tick_params(axis="y", colors="0.4")
    ln1, lbl1 = ax1.get_legend_handles_labels()
    ln2, lbl2 = ax1b.get_legend_handles_labels()
    ax1.legend(ln1 + ln2, lbl1 + lbl2, loc="upper right", fontsize=9)

    # ---- panel 2: spectrum ----
    ax2.plot(freqs, mag / mag.max(), color="tab:blue", lw=0.9)
    ax2.axvspan(-guard_hz, guard_hz, color="0.8", alpha=0.5,
                label="guard band (clutter)")
    ax2.axhline(0, color="k", lw=0.5)
    ax2.axvline(ref_an, color=C_ANALYTIC, ls="--", lw=1.4,
                label="analytic %+.2f Hz" % ref_an)
    ax2.axvline(ref_ne, color=C_NATIVE, ls=":", lw=1.8,
                label="nativeE %+.2f Hz" % ref_ne)
    if "centroid_hz" in ext:
        ax2.plot([ext["centroid_hz"]], [1.0], marker="v", color=C_CENT, ms=9,
                 label="centroid %+.2f Hz" % ext["centroid_hz"])
    if "peak_hz" in ext:
        ax2.plot([ext["peak_hz"]], [1.0], marker="^", color=C_PEAK, ms=9,
                 label="peak %+.2f Hz" % ext["peak_hz"])
    ax2.set_xlim(-90, 15)
    ax2.set_ylim(0, 1.08)
    ax2.set_xlabel("f [Hz]")
    ax2.set_ylabel("|H(f)| (norm.)")
    ax2.grid(alpha=0.3)
    ax2.legend(loc="upper left", fontsize=9)

    # ---- panel 3: gate metric (per-window) ----
    ax3.plot(t_win, win_est["centroid_hz"], "o-", color=C_CENT, ms=5, lw=1.2,
             label="centroid (windowed)")
    ax3.plot(t_win, ref_an_win, color=C_ANALYTIC, ls="--", lw=1.4,
             label="analytic (per window)")
    ax3.plot(t_win, ref_ne_win, color=C_NATIVE, ls=":", lw=1.6,
             label="nativeE (per window)")
    ax3.axhspan(gate_ref - gate_hz, gate_ref + gate_hz, color="tab:green",
                alpha=0.12,
                label="%s ± %.2f Hz (gate)" % (gate_ref_name, gate_hz))
    med_err = float(gate_info.get("median_err_hz", np.nan))
    ax3.set_title("gate metric: median |centroid − %s| = %.3f Hz  →  %s"
                  % (gate_ref_name, med_err,
                     "PASS" if gate_info.get("pass") else "FAIL"),
                  fontsize=11,
                  color=("tab:green" if gate_info.get("pass") else "tab:red"))
    ax3.set_xlabel("t [s]")
    ax3.set_ylabel("Doppler [Hz]")
    ax3.grid(alpha=0.3)
    ax3.legend(loc="best", fontsize=9)

    fig.tight_layout(rect=(0, 0, 1, 0.94))
    out_path = os.path.join(out_dir, "t15_plot_%s.png" % name)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    print("wrote %s" % out_path)
    return {"name": name, "mode": mode, "freqs": freqs, "mag": mag,
            "t_win": t_win, "centroid": win_est["centroid_hz"],
            "ref_an": ref_an, "ref_ne": ref_ne}


def stft(x, fs, win_s, hop_s, zero_pad=4):
    """Magnitude STFT of a complex signal -> (freqs, times, |STFT| matrix).

    Frames of ``win_s`` seconds, hop ``hop_s``, Hann window, zero-padded FFT.
    """
    n = len(x)
    win = int(round(win_s * fs))
    hop = max(1, int(round(hop_s * fs)))
    if win > n:
        win = n
        hop = max(1, n // 4)
    window = np.hanning(win)
    n_fft = int(2 ** np.ceil(np.log2(zero_pad * win)))
    starts = list(range(0, n - win + 1, hop))
    if not starts:
        starts = [0]
    cols = np.empty((len(starts), n_fft))
    times = np.empty(len(starts))
    for k, s in enumerate(starts):
        seg = x[s:s + win] * window
        cols[k] = np.abs(np.fft.fft(seg, n_fft))
        times[k] = (s + 0.5 * win) / fs
    freqs = np.fft.fftfreq(n_fft, 1.0 / fs)
    order = np.argsort(freqs)                 # ascending, for the heatmap
    return freqs[order], times, cols[:, order].T   # (n_fft, n_frames)


# Visual style constants follow human-mesh/sionna_walk/render_raytracing.py
# (make_micro_doppler_spectrogram) so both projects emit micro-Doppler
# spectrograms in the same visual language.
SPECTRO_BG_HEX = "#0a101b"
SPECTRO_FG = "#f3f7fc"
SPECTRO_LABEL = "#d6e0ee"
SPECTRO_TICK = "#9eaec6"
SPECTRO_SPINE = (0.14, 0.2, 0.29)
SPECTRO_FOOT = (0.44, 0.51, 0.61)
GAIT_LOOP_S = 30.0 / 24.0   # walk-mesh gait loop: 30 frames @ 24 fps = 1.25 s


def plot_spectrogram(run_dir, out_dir, win_s, hop_s, ylim):
    """Micro-Doppler spectrogram in the sionna_walk reference style.

    Visual language follows ``make_micro_doppler_spectrogram()`` of
    human-mesh/sionna_walk: per-frame normalization to the own maximum
    (0 dB), 3-tap binomial smoothing along the Doppler axis, 10*log10
    with a -45 dB floor, turbo colormap on a dark background, bilinear
    interpolation, power-weighted <f_D> curve, gait-loop boundaries and
    German labels with a method footnote.

    The data basis differs from the reference (stated in the footnote):
    our gate trace is a single-tone CSI time series, so the image is a
    Hann-window power spectrogram (STFT) of the clutter-removed CSI
    instead of a per-frame histogram of per-path Doppler shifts.  The
    <f_D> curve uses the run's energy-weighted native ``Paths.doppler``
    mean (``native_e``), the analogue of the reference's per-frame
    power-weighted mean.
    """
    name = os.path.basename(os.path.normpath(run_dir))
    data, meta = load_run(run_dir)
    h, fs = data["h"], float(data["fs"])
    params = meta.get("params", {})
    mode = params.get("scatterer", "?")
    gate_info = meta.get("gate", {})

    # clutter removing: the static LoS dominates |h| by ~50x in power, so the
    # spectrogram of the mean-removed series shows the scatterer signature.
    h_ac = h - np.mean(h)
    freqs, times, S = stft(h_ac, fs, win_s, hop_s)  # S: (n_fft, n_frames)

    # reference style: per-frame (here: per STFT window) normalization to the
    # own maximum, 3-tap binomial smoothing along the Doppler axis, dB with floor
    col_max = S.max(axis=0)
    col_max[col_max <= 0] = 1.0
    S = S / col_max[None, :]
    Sp = np.pad(S, ((1, 1), (0, 0)), mode="edge")
    S = 0.25 * Sp[:-2] + 0.5 * Sp[1:-1] + 0.25 * Sp[2:]
    S_db = 10.0 * np.log10(np.clip(S, 1e-5, 1.0))
    db_floor = -45.0

    # imshow stretches the whole matrix over the extent, so slice it to the
    # requested Doppler window (the STFT covers +-fs/2) before plotting.
    # ``times`` are window CENTERS, so extend the x-extent by half a window
    # on each side; otherwise the image is shifted by half a window and the
    # edges of the trace fall outside the plot.
    sel = (freqs >= ylim[0]) & (freqs <= ylim[1])
    S_db = S_db[sel]
    win_eff = min(int(round(win_s * fs)), len(h_ac)) / fs
    x0, x1 = times[0] - 0.5 * win_eff, times[-1] + 0.5 * win_eff
    extent = [x0, x1, freqs[sel][0], freqs[sel][-1]]

    fig, ax = plt.subplots(figsize=(13.0, 6.4), dpi=150)
    fig.patch.set_facecolor(SPECTRO_BG_HEX)
    ax.set_facecolor(SPECTRO_BG_HEX)
    im = ax.imshow(S_db, extent=extent,
                   origin="lower", aspect="auto", cmap="turbo",
                   vmin=db_floor, vmax=0.0, interpolation="bilinear")
    # power-weighted body translation: energy-weighted native Doppler mean,
    # plotted on the full per-sample grid (native_e is smooth, ~0.3 Hz std)
    # so the curve spans the whole trace like the reference's per-frame curve.
    ne = data["native_e"]
    t_all = np.arange(len(ne)) / fs
    ok = np.isfinite(ne)
    ax.plot(t_all[ok], ne[ok], color=SPECTRO_FG, lw=1.6, ls="--",
            label="⟨f_D⟩ leistungsgewichtet (Körpertranslation)")
    # gait-loop boundaries of the walk mesh (30 frames @ 24 fps)
    k = 1
    while k * GAIT_LOOP_S < x1:
        ax.axvline(k * GAIT_LOOP_S, color=(0.45, 0.55, 0.7), lw=0.9,
                   ls=":", alpha=0.8)
        ax.text(k * GAIT_LOOP_S + 0.02, ylim[1] - (ylim[1] - ylim[0]) * 0.045,
                "Loop %d" % (k + 1), color=(0.62, 0.72, 0.86), fontsize=9)
        k += 1
    cbar = fig.colorbar(im, ax=ax, pad=0.012)
    cbar.set_label("Intensität [dB rel. Fenster-Maximum]",
                   color=SPECTRO_LABEL, fontsize=11)
    cbar.ax.tick_params(colors=SPECTRO_TICK, labelsize=9.5)
    cbar.outline.set_edgecolor(SPECTRO_SPINE)
    ax.set_title("Micro-Doppler-Spektrogramm · Gehender Mensch · 5,2 GHz "
                 "(Sionna RT, %s run, gate: %s)"
                 % (mode, "PASS" if gate_info.get("pass") else "FAIL"),
                 color=SPECTRO_FG, fontsize=15, pad=12)
    ax.set_xlabel("Zeit [s]", color=SPECTRO_LABEL, fontsize=12)
    ax.set_ylabel("Doppler-Frequenz [Hz]", color=SPECTRO_LABEL, fontsize=12)
    ax.tick_params(colors=SPECTRO_TICK, labelsize=10)
    for spine in ax.spines.values():
        spine.set_color(SPECTRO_SPINE)
    ax.legend(loc="lower left", fontsize=9.5, frameon=True,
              facecolor=SPECTRO_BG_HEX, edgecolor=SPECTRO_SPINE,
              labelcolor=SPECTRO_LABEL)
    win_n = int(round(win_s * fs))
    n_fft = int(2 ** np.ceil(np.log2(4 * win_n)))
    fig.text(0.012, 0.012,
             "Basis: STFT der mittelwertentfernten Einzelton-CSI · "
             "Hann %.2f s / Hop %.2f s / FFT %d · per-Fenster-Norm (0 dB) "
             "+ 3-Tap-Glättung · ⟨f_D⟩ energiegewichteter nativer "
             "Paths.doppler · Gang-Loop %.2f s"
             % (win_s, hop_s, n_fft, GAIT_LOOP_S),
             color=SPECTRO_FOOT, fontsize=8.2)
    fig.tight_layout(rect=(0, 0.035, 1, 1))
    out_path = os.path.join(out_dir, "t15_plot_spectrogram_%s.png" % name)
    tmp = out_path + ".tmp.png"
    fig.savefig(tmp, facecolor=SPECTRO_BG_HEX, dpi=150)
    plt.close(fig)
    os.replace(tmp, out_path)
    print("wrote %s" % out_path)


def plot_compare(runs, out_dir):
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 9))
    colors = ["tab:blue", "tab:red", "tab:green", "tab:purple"]
    for i, r in enumerate(runs):
        c = colors[i % len(colors)]
        ax1.plot(r["freqs"], r["mag"] / r["mag"].max(), color=c, lw=0.9,
                 label="%s (%s)" % (r["name"], r["mode"]))
        ax2.plot(r["t_win"], r["centroid"], "o-", color=c, ms=4, lw=1.1,
                 label="%s centroid" % r["name"])
    # analytic reference of the first run (same geometry for all runs)
    ax1.axvline(runs[0]["ref_an"], color=C_ANALYTIC, ls="--", lw=1.4,
                label="analytic %+.2f Hz" % runs[0]["ref_an"])
    ax2.axhline(runs[0]["ref_an"], color=C_ANALYTIC, ls="--", lw=1.2,
                label="analytic %+.2f Hz" % runs[0]["ref_an"])
    ax1.set_xlim(-90, 15)
    ax1.set_ylim(0, 1.08)
    ax1.set_xlabel("f [Hz]")
    ax1.set_ylabel("|H(f)| (norm.)")
    ax1.set_title("T1.5 comparison — spectra (mean-removed CSI, Hann, zero-padded)")
    ax1.grid(alpha=0.3)
    ax1.legend(loc="upper left", fontsize=9)
    ax2.set_xlabel("t [s]")
    ax2.set_ylabel("Doppler [Hz]")
    ax2.set_title("per-window spectral centroid vs analytic")
    ax2.grid(alpha=0.3)
    ax2.legend(loc="best", fontsize=9)
    fig.tight_layout()
    out_path = os.path.join(out_dir, "t15_plot_compare.png")
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    print("wrote %s" % out_path)


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("run_dirs", nargs="+",
                   help="gate run directories (containing t15_timeseries.npz)")
    p.add_argument("--out", default="",
                   help="output directory for the PNGs (default: each run dir)")
    p.add_argument("--stft-window", type=float, default=0.5,
                   help="spectrogram STFT window length [s] (default 0.5)")
    p.add_argument("--stft-hop", type=float, default=0.05,
                   help="spectrogram STFT hop [s] (default 0.05)")
    p.add_argument("--ylim", type=float, nargs=2, default=(-90.0, 0.0),
                   metavar=("LO", "HI"),
                   help="spectrogram Doppler axis limits [Hz] (default -90 0)")
    args = p.parse_args()

    out_dir = args.out or os.path.abspath(args.run_dirs[0])
    os.makedirs(out_dir, exist_ok=True)

    results = [plot_run(rd, out_dir) for rd in args.run_dirs]
    if len(results) > 1:
        plot_compare(results, out_dir)
    for rd in args.run_dirs:
        plot_spectrogram(rd, out_dir, args.stft_window, args.stft_hop,
                         tuple(args.ylim))
    return 0


if __name__ == "__main__":
    sys.exit(main())