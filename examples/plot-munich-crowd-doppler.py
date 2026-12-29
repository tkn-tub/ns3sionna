#!/usr/bin/env python3
"""Build a five-link Doppler map from broadcast, periodic or packet CSI."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


SAMPLES_PER_SECOND = 1000
WINDOW_CANDIDATES = (512, 256, 128, 96, 64)
MAX_GAP_S = 0.005
MIN_COVERAGE = 0.9


def read_trace(path, periodic=False, broadcast=False):
    # time in ns, wideband loss in dB, interleaved real/imaginary CFR.
    with path.open() as stream:
        header = stream.readline()
        if broadcast:
            prefix = "csi_time_ns,ppdu_id,rx_node_id,tx_time_ns,rx_time_ns,wb_loss_db,"
        else:
            time_column = "sample_time_ns" if periodic else "rx_time_ns"
            prefix = f"{time_column},wb_loss_db,"
        if not header.startswith(prefix):
            raise ValueError(f"{path}: unexpected CSI columns")
        if not stream.readline():
            return np.empty(0), np.empty((0, 0), dtype=complex)

    table = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    if not np.all(np.isfinite(table)):
        raise ValueError(f"{path}: nonfinite CSI")
    times = table[:, 0] * 1e-9
    loss_column = 5 if broadcast else 1
    field = (table[:, loss_column + 1::2] + 1j * table[:, loss_column + 2::2]) * 10 ** (
        -table[:, loss_column, None] / 20)
    if periodic:
        expected_ns = np.arange(len(times)) * (10**9 // SAMPLES_PER_SECOND)
        if not np.array_equal(table[:, 0], expected_ns):
            raise ValueError(f"{path}: expected one CSI sample per millisecond starting at 0")
        return times, field
    # Packets from one aggregate can have the same timestamp. At different
    # timestamps an unchanged CFR is a valid observation of the sampled link.
    unique_times = np.r_[True, np.diff(times) > 0]
    return times[unique_times], field[unique_times]


def doppler_map(times, field, window_samples, periodic=False):
    dt = 1 / SAMPLES_PER_SECOND
    if len(times) < 2:
        return None

    if periodic:
        grid = times
        regular = field
        valid = np.ones(len(grid), dtype=bool)
    else:
        grid = np.arange(np.ceil(times[0] / dt), np.floor(times[-1] / dt) + 1) * dt
        right = np.searchsorted(times, grid).clip(1, len(times) - 1)
        left = right - 1
        gap = times[right] - times[left]
        valid = (gap <= MAX_GAP_S) | (np.abs(times[right] - grid) < 1e-9) | (
            np.abs(times[left] - grid) < 1e-9)
        fraction = (grid - times[left]) / gap
        regular = field[left] + fraction[:, None] * (field[right] - field[left])
    if len(grid) < window_samples:
        return None

    window = np.hanning(window_samples)
    starts = np.arange(0, len(grid) - window_samples + 1, window_samples // 8)
    power = np.full((window_samples, len(starts)), np.nan)
    for column, start in enumerate(starts):
        block = slice(start, start + window_samples)
        present = valid[block]
        if np.mean(present) < MIN_COVERAGE:
            continue
        samples = regular[block]
        # Remove the stationary component and average power across tones.
        weights = window * present
        mean = np.average(samples, axis=0, weights=weights)
        spectrum = np.fft.fftshift(np.fft.fft((samples - mean) * weights[:, None], axis=0), axes=0)
        power[:, column] = np.mean(np.abs(spectrum) ** 2, axis=1) / np.dot(weights, weights)
    if not np.any(np.isfinite(power)) or (not periodic and np.nanmax(power) <= 0):
        return None
    frequencies = np.fft.fftshift(np.fft.fftfreq(window_samples, d=dt))
    midpoint_times = grid[starts + window_samples // 2]
    return midpoint_times, frequencies, power


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--source", choices=("auto", "broadcast", "periodic", "packet"), default="auto",
                        help="Prefer broadcast or periodic CSI when present by default")
    args = parser.parse_args()
    broadcast = args.source == "broadcast" or (
        args.source == "auto" and any(args.run_dir.glob("sta-*-broadcast-csi.csv")))
    periodic = args.source == "periodic" or (
        args.source == "auto" and not broadcast and any(args.run_dir.glob("sta-*-periodic-csi.csv")))
    suffix = "-broadcast-csi.csv" if broadcast else "-periodic-csi.csv" if periodic else "-csi.csv"
    figure, axes = plt.subplots(5, 1, figsize=(11, 12), sharex=True, layout="constrained")
    traces = []
    for station in range(1, 6):
        times, field = read_trace(args.run_dir / f"sta-{station}{suffix}", periodic=periodic,
                                  broadcast=broadcast)
        changed = 1 + np.count_nonzero(np.any(field[1:] != field[:-1], axis=1)) if len(times) else 0
        print(f"STA {station}: {len(times)} CSI timestamps, {changed} field segments")
        traces.append((times, field))
    if periodic and (not len(traces[0][0]) or len({len(times) for times, _ in traces}) != 1):
        raise SystemExit("Periodic CSI requires the same nonempty time grid for all five STAs")

    # Use one window length for all panels. Try shorter windows when
    # bursty delivery prevents a longer valid interval.
    best_coverage = 0
    results = []
    chosen_window = WINDOW_CANDIDATES[0]
    for window in WINDOW_CANDIDATES:
        candidate = [doppler_map(times, field, window, periodic=periodic) for times, field in traces]
        coverage = sum(result is not None for result in candidate)
        if coverage > best_coverage:
            best_coverage, results, chosen_window = coverage, candidate, window
        if coverage == len(traces):
            break
    peaks = [np.nanmax(result[2]) for result in results if result is not None]
    if not peaks:
        raise SystemExit("No usable Doppler window: check the channel data and duration")
    print(f"Doppler window: {chosen_window} ms, resolution {SAMPLES_PER_SECOND / chosen_window:.2f} Hz")
    reference = max(peaks) or 1.0
    for station, (ax, result) in enumerate(zip(axes, results), start=1):
        ax.set_ylabel(f"STA {station}\nDoppler (Hz)")
        if result is None:
            ax.text(.5, .5, "Insufficient CSI coverage", transform=ax.transAxes,
                    ha="center", va="center")
        else:
            times, frequencies, power = result
            measured = np.count_nonzero(np.isfinite(power[0]))
            print(f"STA {station}: {measured}/{len(times)} usable Doppler windows")
            db = 10 * np.log10(np.maximum(power / reference, 1e-12))
            plotted = ax.pcolormesh(times, frequencies, db, shading="nearest",
                                    cmap="magma", vmin=-45, vmax=0)
        ax.set_ylim(-150, 150)
    axes[-1].set_xlabel("Simulation time (s)")
    figure.colorbar(plotted, ax=axes, label="Doppler power (dB relative to the run peak)")
    capture = "Broadcast CSI" if broadcast else "Periodic CSI" if periodic else "Packet CSI"
    figure.suptitle(f"Munich outdoor · {capture} · {chosen_window} ms window")
    output = args.run_dir / "micro-doppler-map.png"
    figure.savefig(output, dpi=150)
    print(output)


if __name__ == "__main__":
    main()
