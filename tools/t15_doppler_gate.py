#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""T1.5 Doppler gate for the device-free-localization mesh approach.

Controlled, Sionna-only validation that the Doppler an APPLICATION derives
from the CSI of a moving scatterer matches bistatic theory -- the gate that
must pass before the Stage-2 (200 pkt/s) scenario is built.  See
``doc/device-free-localization.md``, section "T1.5-Gate".

Method
------
* Static, quasi-monostatic TX/RX.  The scatterer travels *radially away* along
  a straight line, so the bistatic Doppler is single-signed and large
  (``~ -2*v/lambda``) over the whole window -- unlike a TX-RX-crossing path,
  whose bistatic Doppler sweeps through zero.
* The human mesh is placed with the SERVER'S EXACT animation math
  (``ns3sionna_server._load_passive_animation`` + the real
  ``_place_passive_objects`` driven through a minimal fake env), so the gate
  exercises the production code path, a re-implementation would not.
* Per CSI request: a full retrace (``PathSolver``), one single-frequency CFR
  snapshot at the carrier, plus the native ``Paths.doppler`` and field
  amplitude of every human-interacting path.
* Application-side extraction (what Stage 2 will run on the CSI stream):
  clutter removing (mean removal) -> Hann-windowed, zero-padded FFT ->
  spectral peak (parabolic interpolation), power-spectrum centroid and a
  phase-difference estimate.
* References:
    - analytic bistatic point-scatterer Doppler at the body center,
      ``f_D = -(1/lambda) * d(|S-T| + |S-R|)/dt``;
    - the field-POWER-weighted mean of the native ``Paths.doppler`` over the
      human-interacting paths (the exact effective Doppler the simulated
      channel imparts).

Sign and frequency conventions
------------------------------
``Paths.cir()`` ALREADY folds the carrier phase ``exp(-j 2 pi f_c tau)`` into
the path coefficients, and ``Paths.cfr(frequencies=...)`` then applies
``exp(-j 2 pi f tau)`` for the given ``frequencies`` -- i.e. ``frequencies``
are treated as OFFSETS from the carrier, not absolute frequencies.  A
single-tone CSI AT the carrier therefore needs ``frequencies=[0.0]``; passing
``[f_c]`` evaluates the CFR at 2*f_c and DOUBLES every Doppler shift (this
was the source of an earlier spurious "2x" artifact: a receding scatterer at
-33 Hz appeared as -66 Hz in the CSI).  The ns-3 server is unaffected because
``subcarrier_frequencies()`` returns baseband offsets centered at 0.

With ``frequencies=[0.0]`` the CSI spectral sign MATCHES ``Paths.doppler``
and the bistatic convention: a receding scatterer gives a NEGATIVE spectral
frequency in both (verified: analytic -33.0, native -32.9, CSI centroid
-33.0 Hz for the same geometry).  No sign flip is applied anywhere.

Diffuse spread caveat
---------------------
A clothed human is an EXTENDED, LOSSY, diffuse scatterer: its contribution to
the channel is a spread of Doppler shifts (not one line), and its moving
shadow modulates the static multipath ("shadow clutter").  The raw CSI
*spectral peak* therefore scatters by a few Hz (it picks whichever lobe of the
spread + clutter residual is strongest) and is NOT a consistent estimator.
The statistically consistent estimator is the power-spectrum CENTROID: by
Wiener-Khinchin it equals the field-POWER-weighted mean of the native
``Paths.doppler`` over exactly the paths that form the channel, so it tracks
the effective Doppler regardless of spread.  The ``point`` mode (a small
sphere) isolates the pipeline+theory validation; the ``mesh`` mode
characterizes the real effective Doppler.  ``synthetic`` validates the
extraction math on a known signal (CPU-only, no ray tracing).

Gate
----
Median over sliding windows of ``|centroid - reference|`` < ``--gate-hz``
(the doc's T1.5 "Medianfehler ... < 0,5 Hz").  Reference = analytic bistatic
point-scatterer Doppler for ``synthetic``/``point`` (the doc's "analytischer
Punktstreuer als Doppler-Quelle" fallback); = native energy-weighted Doppler
for ``mesh`` (the effective Doppler the channel actually imparts).

Usage
-----
    python tools/t15_doppler_gate.py --scatterer point  --fs 200 --duration 3
    python tools/t15_doppler_gate.py --scatterer mesh   --fs 200 --duration 3
    python tools/t15_doppler_gate.py --scatterer synthetic
"""

import argparse
import datetime
import json
import os
import subprocess
import sys

import numpy as np

# --------------------------------------------------------------------------
# Repository layout.  The server module uses bare imports (``from mobility
# import *``, ``from common import message_pb2``) and the scene/mesh paths are
# resolved relative to the scene XML, so we only need SERVER_DIR on sys.path;
# we do NOT chdir (keeps --out and CWD-independent behaviour).
# --------------------------------------------------------------------------
TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(TOOLS_DIR)
SERVER_DIR = os.path.join(REPO_ROOT, "model", "ns3sionna")

# Physical / scenario constants (match examples/example-sionna-sensing-mobile.cc:
# WiFi channel 42 -> 5210 MHz center; 1x1 arrays).
FC = 5.21e9                 # carrier frequency [Hz]
C = 299792458.0             # speed of light [m/s]
LAMBDA = C / FC             # wavelength [m] ~ 0.05754
TX_POS = np.array([1.0, 2.0, 1.0])    # static transmitter (AP side)
RX_POS = np.array([1.3, 2.0, 1.0])    # static receiver, quasi-monostatic
SCENE_XML = os.path.join(SERVER_DIR, "models", "simple_room", "simple_room.xml")
ANIM_MANIFEST = os.path.join(SERVER_DIR, "models", "simple_room",
                             "meshes", "human_walk", "human_walk_animation.json")
SCATTERER_START = np.array([2.0, 2.0, 0.86])   # AABB-center start (feet on floor)
PASSIVE_ID = 1000001


# --------------------------------------------------------------------------
# Server-module import (exact animation math + material params).
# --------------------------------------------------------------------------
def import_server():
    if SERVER_DIR not in sys.path:
        sys.path.insert(0, SERVER_DIR)
    import sionna.rt  # noqa: F401  must precede mitsuba
    import ns3sionna_server as srv
    from mobility import WaypointMobility
    return srv, WaypointMobility


def analytic_doppler(s_pos, v_vec):
    """Bistatic point-scatterer Doppler [Hz] at scatterer position ``s_pos``.

    ``f_D = -(1/lambda) * d(|S-T| + |S-R|)/dt = -(1/lambda) (u_T + u_R) . v``
    with ``u_T``, ``u_R`` the unit vectors from TX/RX to the scatterer.
    Negative when the scatterer recedes.  This is the same convention as
    Sionna's native ``Paths.doppler`` (NOT the CSI spectral sign).
    """
    u_t = (s_pos - TX_POS) / np.linalg.norm(s_pos - TX_POS)
    u_r = (s_pos - RX_POS) / np.linalg.norm(s_pos - RX_POS)
    return -(1.0 / LAMBDA) * float(np.dot(u_t + u_r, v_vec))


# --------------------------------------------------------------------------
# Scene construction (static TX/RX + scatterer object).
# --------------------------------------------------------------------------
def build_scene(srv, scatterer):
    from sionna.rt import (load_scene, Transmitter, Receiver, PlanarArray,
                           load_mesh, SceneObject, RadioMaterial)
    import mitsuba as mi

    scene = load_scene(SCENE_XML)
    scene.frequency = FC
    scene.bandwidth = 80e6
    scene.tx_array = PlanarArray(num_rows=1, num_cols=1, pattern="tr38901",
                                 polarization="V", vertical_spacing=0.5,
                                 horizontal_spacing=0.5)
    scene.rx_array = PlanarArray(num_rows=1, num_cols=1, pattern="dipole",
                                 polarization="V", vertical_spacing=0.5,
                                 horizontal_spacing=0.5)
    scene.add(Transmitter(name="tx", position=TX_POS.tolist(),
                          orientation=(0.0, 0.0, 0.0)))
    scene.add(Receiver(name="rx", position=RX_POS.tolist(),
                       orientation=(0.0, 0.0, 0.0)))

    material = RadioMaterial(name="human_body", **srv.HUMAN_BODY_MATERIAL_PARAMS)

    if scatterer == "mesh":
        anim = srv.SionnaEnv._load_passive_animation(None, ANIM_MANIFEST, PASSIVE_ID)
        mesh = load_mesh(anim["first_frame"])
        obj = SceneObject(mi_mesh=mesh, name="passive-%d" % PASSIVE_ID,
                          radio_material=material,
                          position=mi.Point3f(*SCATTERER_START.tolist()))
        scene.add(obj)
        return scene, obj, {"animation": anim, "align_to_heading": True}
    if scatterer == "point":
        sphere_path = _ensure_point_sphere()
        mesh = load_mesh(sphere_path)
        obj = SceneObject(mi_mesh=mesh, name="point-scatterer",
                          radio_material=material,
                          position=mi.Point3f(*SCATTERER_START.tolist()))
        scene.add(obj)
        return scene, obj, {"animation": None, "align_to_heading": False}
    raise ValueError("unknown scatterer %r" % scatterer)


_POINT_SPHERE = None


def _ensure_point_sphere(radius=0.05, rings=16, segments=24):
    """Write (once) a small UV-sphere PLY used as a near-point scatterer."""
    global _POINT_SPHERE
    if _POINT_SPHERE is not None and os.path.isfile(_POINT_SPHERE):
        return _POINT_SPHERE
    import tempfile
    verts = []
    for i in range(rings + 1):
        phi = np.pi * i / rings
        for j in range(segments):
            theta = 2 * np.pi * j / segments
            verts.append((radius * np.sin(phi) * np.cos(theta),
                          radius * np.sin(phi) * np.sin(theta),
                          radius * np.cos(phi)))
    faces = []
    for i in range(rings):
        for j in range(segments):
            v0 = i * segments + j
            v1 = i * segments + (j + 1) % segments
            v2 = (i + 1) * segments + (j + 1) % segments
            v3 = (i + 1) * segments + j
            if i != 0:
                faces.append((v0, v1, v2))
            if i != rings - 1:
                faces.append((v0, v2, v3))
    fd, path = tempfile.mkstemp(suffix=".ply", prefix="t15_sphere_")
    with os.fdopen(fd, "w") as fh:
        fh.write("ply\nformat ascii 1.0\n")
        fh.write("element vertex %d\n" % len(verts))
        fh.write("property float x\nproperty float y\nproperty float z\n")
        fh.write("element face %d\n" % len(faces))
        fh.write("property list uchar int vertex_indices\nend_header\n")
        for v in verts:
            fh.write("%.6f %.6f %.6f\n" % v)
        for fc in faces:
            fh.write("3 %d %d %d\n" % fc)
    _POINT_SPHERE = path
    return path


# --------------------------------------------------------------------------
# Ray-traced CSI time series (mesh / point modes).
# --------------------------------------------------------------------------
def run_rt_timeseries(srv, WaypointMobility, scatterer, args):
    import mitsuba as mi
    import drjit as dr
    from sionna.rt import PathSolver

    scene, obj, aux = build_scene(srv, scatterer)

    # Radial path: travel straight away from TX/RX for the whole window (plus a
    # margin) so the bistatic Doppler stays single-signed and large.
    distance = args.speed * (args.duration + 0.5)
    end = SCATTERER_START + np.array([distance, 0.0, 0.0])
    mobility = WaypointMobility(PASSIVE_ID,
                                [(SCATTERER_START.tolist(), 0.0),
                                 (end.tolist(), 0.0)],
                                args.speed, history_limit=10)

    class FakeEnv:
        """Minimal stand-in exposing exactly what _place_passive_objects needs."""
        MOBILITY_EPS = 1e-9

        def __init__(self):
            self.scene = scene
            self._passive_gt_file = None
            self.passive_objects = {PASSIVE_ID: {
                "mobility": mobility, "object": obj,
                "explicit_orientation": None,
                "align_to_heading": aux["align_to_heading"],
                "animation": aux["animation"]}}

    fake = FakeEnv()
    solver = PathSolver(deterministic=True)

    n = int(round(args.fs * args.duration))
    h = np.empty(n, dtype=complex)
    native_e = np.full(n, np.nan)    # energy-weighted native doppler [Hz]
    native_f = np.full(n, np.nan)    # field-weighted native doppler [Hz]
    n_human = np.zeros(n, dtype=int)
    analytic = np.full(n, np.nan)
    positions = np.empty((n, 3))
    v_vec = np.array([args.speed, 0.0, 0.0])

    for i in range(n):
        t_ns = int(round(i / args.fs * 1e9))
        srv.SionnaEnv._place_passive_objects(fake, t_ns)
        paths = solver(scene=scene, max_depth=args.depth,
                       samples_per_src=args.samples, los=True,
                       specular_reflection=True, diffuse_reflection=True,
                       refraction=True, synthetic_array=False, diffraction=False,
                       edge_diffraction=False, diffraction_lit_region=False,
                       seed=args.seed)
        # IMPORTANT: Paths.cfr() treats `frequencies` as an OFFSET from the
        # carrier (cir() already folds in the carrier phase exp(-j2 pi FC tau)).
        # A single-tone CSI AT the carrier therefore needs frequencies=[0.0];
        # passing [FC] would evaluate the CFR at 2*FC and DOUBLE every Doppler
        # shift (the source of an earlier spurious "2x" artifact).  This matches
        # how ns3sionna_server drives cfr() with baseband subcarrier offsets.
        h[i] = np.asarray(paths.cfr(frequencies=[0.0], sampling_frequency=1.0,
                                    num_time_steps=1, normalize_delays=True,
                                    normalize=False, out_type="numpy")).ravel()[0]
        dop = np.asarray(paths.doppler).ravel()
        amp = np.abs(np.asarray(paths.a))
        amp_pow = (amp ** 2).reshape(-1, amp.shape[-1]).sum(axis=0)
        human = np.abs(dop) > 1e-6
        n_human[i] = int(human.sum())
        if human.sum():
            native_e[i] = float(np.dot(amp_pow[human], dop[human]) / np.sum(amp_pow[human]))
            fld = np.sqrt(amp_pow[human])
            native_f[i] = float(np.dot(fld, dop[human]) / np.sum(fld))
        s_pos = np.asarray(mobility.pos)
        positions[i] = s_pos
        analytic[i] = analytic_doppler(s_pos, v_vec)
        if i % max(1, n // 10) == 0:
            print("  t=%.2fs |h|=%.4g human=%d nativeE=%.2f analytic=%.2f"
                  % (i / args.fs, abs(h[i]), n_human[i], native_e[i], analytic[i]),
                  flush=True)

    return {
        "h": h, "fs": args.fs, "native_e": native_e, "native_f": native_f,
        "n_human": n_human, "analytic": analytic, "positions": positions,
        "speed": args.speed,
    }


# --------------------------------------------------------------------------
# Synthetic CSI (extraction self-test, CPU-only, no ray tracing).
# --------------------------------------------------------------------------
def run_synthetic(args):
    n = int(round(args.fs * args.duration))
    t = np.arange(n) / args.fs
    rng = np.random.default_rng(args.seed)
    # The CSI spectral convention MATCHES the physical/bistatic convention:
    # a receding scatterer gives a NEGATIVE spectral frequency.  (Verified
    # against ray-traced data: cir() folds in the carrier phase, so the human
    # contribution is ~ exp(-j2 pi FC tau(t)) and tau GROWS for a receding
    # scatterer -> the phase rotates negative.)  No sign flip is applied.
    f_d = -2.0 * args.speed / LAMBDA      # physical Doppler, receding -> negative
    h = (3.0 + 1.0 * np.exp(1j * (2 * np.pi * f_d * t + 0.7))
         + 0.05 * (rng.standard_normal(n) + 1j * rng.standard_normal(n)))
    analytic = np.full(n, f_d)   # bistatic convention (receding -> negative)
    return {"h": h, "fs": args.fs, "native_e": np.full(n, f_d),
            "native_f": np.full(n, f_d), "n_human": np.full(n, 1),
            "analytic": analytic, "positions": np.zeros((n, 3)),
            "speed": args.speed}


# --------------------------------------------------------------------------
# Application-side Doppler extraction from a CSI time series.
# --------------------------------------------------------------------------
def extract_doppler(h, fs, guard_hz=5.0, zero_pad=8):
    """Clutter removing + windowed zero-padded FFT -> peak / centroid / phase.

    Returns frequencies in the physical/bistatic convention: a receding
    scatterer gives a NEGATIVE frequency, matching ``Paths.doppler`` and the
    analytic bistatic Doppler (no sign flip is applied).
    """
    n = len(h)
    h_ac = h - np.mean(h)
    window = np.hanning(n)
    n_fft = int(2 ** np.ceil(np.log2(zero_pad * n)))
    H = np.fft.fft(h_ac * window, n_fft)
    freqs = np.fft.fftfreq(n_fft, 1.0 / fs)
    mag = np.abs(H)
    power = mag ** 2

    band = np.abs(freqs) >= guard_hz          # exclude DC + very low clutter
    fb, mb, pb = freqs[band], mag[band], power[band]

    # Spectral peak with parabolic interpolation on the magnitude.
    k = int(np.argmax(mb))
    if 0 < k < len(mb) - 1:
        y0, y1, y2 = mb[k - 1], mb[k], mb[k + 1]
        denom = (y0 - 2 * y1 + y2)
        delta = 0.5 * (y0 - y2) / denom if denom != 0 else 0.0
    else:
        delta = 0.0
    df = fs / n_fft
    f_peak = float(fb[k] + delta * df)

    # Power-spectrum centroid over the band.
    f_centroid = float(np.dot(fb, pb) / np.sum(pb))

    # Phase-difference estimate (median of per-sample phase increments).
    dphi = np.angle(h_ac[1:] * np.conj(h_ac[:-1]))
    f_phase_median = float(np.median(dphi) * fs / (2 * np.pi))
    # Least-squares slope of the unwrapped phase (mean instantaneous freq).
    phase = np.unwrap(np.angle(h_ac))
    f_phase_lsq = float(np.polyfit(np.arange(n) / fs, phase, 1)[0] / (2 * np.pi))

    return {
        "peak_hz": f_peak,
        "centroid_hz": f_centroid,
        "phase_median_hz": f_phase_median,
        "phase_lsq_hz": f_phase_lsq,
        "n_fft": n_fft,
        "df_hz": df,
    }


def extract_doppler_windows(h, fs, window_s=2.0, hop_s=None, guard_hz=5.0,
                            zero_pad=8):
    """Sliding-window extraction -> per-window centroid/peak/phase estimates.

    The doc's T1.5 gate is a *median* error over the trajectory, so we estimate
    the Doppler on many overlapping windows and aggregate with the median (and
    a robust spread, the median absolute deviation).  Each window is mean-removed
    and Hann-windowed independently; the reference (analytic / native) must be
    aggregated over the same window for a fair comparison.

    Returns a dict of per-window arrays in the physical/bistatic convention
    (receding -> negative), matching ``Paths.doppler`` and the analytic
    reference; no sign flip is applied.
    """
    n = len(h)
    bounds = _window_bounds(n, fs, window_s, hop_s)
    if bounds == [(0, n)] and n < 8:
        # Too short for a meaningful spectrum; fall back to the full series.
        full = extract_doppler(h, fs, guard_hz=guard_hz, zero_pad=zero_pad)
        return {k: np.array([full[k]]) for k in
                ("peak_hz", "centroid_hz", "phase_median_hz", "phase_lsq_hz")}

    peaks, cents, phmed, phlsq = [], [], [], []
    for start, end in bounds:
        seg = h[start:end]
        e = extract_doppler(seg, fs, guard_hz=guard_hz, zero_pad=zero_pad)
        peaks.append(e["peak_hz"])
        cents.append(e["centroid_hz"])
        phmed.append(e["phase_median_hz"])
        phlsq.append(e["phase_lsq_hz"])
    return {
        "peak_hz": np.array(peaks),
        "centroid_hz": np.array(cents),
        "phase_median_hz": np.array(phmed),
        "phase_lsq_hz": np.array(phlsq),
    }


def _window_bounds(n, fs, window_s, hop_s):
    """Start/end sample indices of the sliding windows (shared by extractor
    and the reference aggregation so each estimate is compared over its own
    window)."""
    win = int(round(window_s * fs))
    hop = int(round((hop_s if hop_s is not None else window_s / 2.0) * fs))
    if win > n:
        win = n
        hop = max(1, n)
    if win < 8:
        return [(0, n)]
    return [(s, min(s + win, n)) for s in range(0, n - win + 1, hop)]


def _median_mad(x):
    """Median and median-absolute-deviation (robust spread) of a 1-D array."""
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    if x.size == 0:
        return float("nan"), float("nan")
    med = float(np.median(x))
    mad = float(np.median(np.abs(x - med)))
    return med, mad


# --------------------------------------------------------------------------
# Provenance.
# --------------------------------------------------------------------------
def git_commit():
    try:
        return subprocess.check_output(
            ["git", "-C", REPO_ROOT, "rev-parse", "HEAD"],
            text=True).strip()
    except Exception:
        return "unknown"


def backend_info():
    info = {}
    try:
        import mitsuba as mi
        info["mitsuba_variant"] = mi.variant()
    except Exception as exc:
        info["mitsuba_variant"] = "error: %s" % exc
    try:
        import torch
        info["torch"] = torch.__version__
        info["cuda_available"] = bool(torch.cuda.is_available())
        if torch.cuda.is_available():
            info["cuda_device"] = torch.cuda.get_device_name(0)
    except Exception:
        info["torch"] = "not-imported"
    return info


# --------------------------------------------------------------------------
# Main.
# --------------------------------------------------------------------------
def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--scatterer", choices=["mesh", "point", "synthetic"],
                   default="mesh", help="scatterer model (mesh=human walk anim)")
    p.add_argument("--tx", type=float, nargs=3, default=None,
                   metavar=("X", "Y", "Z"), help="transmitter position [m] (default 1,2,1)")
    p.add_argument("--rx", type=float, nargs=3, default=None,
                   metavar=("X", "Y", "Z"), help="receiver position [m] (default 1.3,2,1)")
    p.add_argument("--start", type=float, nargs=3, default=None,
                   metavar=("X", "Y", "Z"),
                   help="scatterer AABB-center start [m] (default 2,2,0.86); "
                        "travel is along +x")
    p.add_argument("--fs", type=float, default=200.0, help="CSI sample rate [Hz]")
    p.add_argument("--duration", type=float, default=3.0, help="window [s]")
    p.add_argument("--speed", type=float, default=0.955, help="scatterer speed [m/s]")
    p.add_argument("--samples", type=int, default=10 ** 6, help="samples_per_src")
    p.add_argument("--depth", type=int, default=3, help="PathSolver max_depth")
    p.add_argument("--seed", type=int, default=42, help="deterministic RT seed")
    p.add_argument("--guard-hz", type=float, default=5.0,
                   help="exclude |f| < this from peak/centroid (DC clutter)")
    p.add_argument("--window-s", type=float, default=2.0,
                   help="sliding-window length [s] for the median-error gate")
    p.add_argument("--hop-s", type=float, default=0.0,
                   help="sliding-window hop [s] (default: half the window)")
    p.add_argument("--gate-hz", type=float, default=0.5,
                   help="max MEDIAN |centroid - reference| over windows for PASS")
    p.add_argument("--out", default="", help="output dir for results (JSON/CSV)")
    args = p.parse_args()

    # Geometry overrides (the module-level constants are the defaults).  The
    # travel direction is always +x, so pick TX/RX/start so that +x is roughly
    # radial (scatterer recedes from TX/RX over the whole window).
    global TX_POS, RX_POS, SCATTERER_START
    if args.tx is not None:
        TX_POS = np.array(args.tx, dtype=float)
    if args.rx is not None:
        RX_POS = np.array(args.rx, dtype=float)
    if args.start is not None:
        SCATTERER_START = np.array(args.start, dtype=float)

    print("T1.5 Doppler gate")
    print("  scatterer=%s fs=%.0f Hz duration=%.1fs speed=%.3f m/s "
          "samples=%d depth=%d seed=%d" %
          (args.scatterer, args.fs, args.duration, args.speed, args.samples,
           args.depth, args.seed))
    print("  lambda=%.5f m  v/lambda=%.3f Hz  -2v/lambda=%.3f Hz"
          % (LAMBDA, args.speed / LAMBDA, -2 * args.speed / LAMBDA))

    if args.scatterer == "synthetic":
        data = run_synthetic(args)
    else:
        srv, WaypointMobility = import_server()
        data = run_rt_timeseries(srv, WaypointMobility, args.scatterer, args)

    h, fs = data["h"], data["fs"]
    moving = data["n_human"] > 0
    analytic, native_e, native_f = data["analytic"], data["native_e"], data["native_f"]

    # ---- full-series estimators (reporting) ----
    # The CSI spectral convention already MATCHES the physical/bistatic
    # convention (receding -> negative); no sign flip is applied, so there is
    # a single set of estimates (no separate "csi" vs "physical" convention).
    ext = extract_doppler(h, fs, guard_hz=args.guard_hz)

    # ---- sliding-window estimators (the doc's *median* error gate) ----
    win_est = extract_doppler_windows(h, fs, window_s=args.window_s,
                                      hop_s=(args.hop_s or None),
                                      guard_hz=args.guard_hz)
    # per-window references aggregated over the SAME window (physical conv.)
    bounds = _window_bounds(len(h), fs, args.window_s, args.hop_s or None)
    ref_an_win, ref_ne_win = [], []
    for start, end in bounds:
        sl = slice(start, end)
        m = moving[sl]
        ref_an_win.append(float(np.nanmean(analytic[sl][m])) if m.any() else np.nan)
        ref_ne_win.append(float(np.nanmean(native_e[sl][m])) if m.any() else np.nan)
    ref_an_win = np.array(ref_an_win)
    ref_ne_win = np.array(ref_ne_win)

    # whole-window reference values (for the summary lines)
    ref_analytic = float(np.nanmean(analytic[moving])) if moving.any() else float("nan")
    ref_native_e = float(np.nanmean(native_e[moving])) if moving.any() else float("nan")
    ref_native_f = float(np.nanmean(native_f[moving])) if moving.any() else float("nan")

    # ---- median errors of each estimator vs each reference (physical conv.) ----
    # windowed estimates are already in the physical/bistatic convention
    # (CSI spectral sign matches the native/bistatic sign); no sign flip.
    w_peak = win_est["peak_hz"]
    w_cent = win_est["centroid_hz"]
    w_phmed = win_est["phase_median_hz"]
    med_cent_an, mad_cent_an = _median_mad(w_cent - ref_an_win)
    med_cent_ne, mad_cent_ne = _median_mad(w_cent - ref_ne_win)
    med_peak_an, _ = _median_mad(w_peak - ref_an_win)
    med_phmed_an, _ = _median_mad(w_phmed - ref_an_win)

    print("\n--- references (bistatic convention, receding -> negative) ---")
    print("  analytic point-scatterer (body center): %+.3f Hz" % ref_analytic)
    print("  native Paths.doppler energy-weighted   : %+.3f Hz" % ref_native_e)
    print("  native Paths.doppler field-weighted    : %+.3f Hz" % ref_native_f)
    print("  (nativeE - analytic) = %+.3f Hz  <- RT Doppler physics check"
          % (ref_native_e - ref_analytic))

    print("\n--- full-series extraction (physical/bistatic convention) ---")
    for k in ("peak_hz", "centroid_hz", "phase_median_hz", "phase_lsq_hz"):
        print("  %-16s: %+8.3f Hz   (vs analytic %+7.3f, vs nativeE %+7.3f)"
              % (k, ext[k], ext[k] - ref_analytic,
                 ext[k] - ref_native_e if np.isfinite(ref_native_e) else float("nan")))

    print("\n--- sliding-window median error (gate metric, %d windows of %.1fs) ---"
          % (len(bounds), args.window_s))
    print("  centroid  vs analytic : median %+7.3f Hz  (MAD %.3f)" % (med_cent_an, mad_cent_an))
    print("  centroid  vs nativeE  : median %+7.3f Hz  (MAD %.3f)" % (med_cent_ne, mad_cent_ne))
    print("  peak      vs analytic : median %+7.3f Hz" % med_peak_an)
    print("  phase-med vs analytic : median %+7.3f Hz" % med_phmed_an)

    # ---- gate ----
    # Reference per the doc's T1.5 definition ("... gegen bistatische Theorie"):
    #   synthetic/point -> analytic bistatic point-scatterer Doppler (the doc's
    #                     "analytischer Punktstreuer als Doppler-Quelle" fallback);
    #   mesh            -> native energy-weighted Doppler (the effective Doppler
    #                     the simulated channel actually imparts; an extended
    #                     diffuse scatterer has no single analytic line).
    # Estimator: spectral CENTROID (= power-weighted mean path Doppler, the
    # statistically consistent estimator for a spread; the raw peak is not).
    if args.scatterer == "mesh":
        gate_ref_name = "nativeE"
        gate_err = med_cent_ne
    else:
        gate_ref_name = "analytic"
        gate_err = med_cent_an
    gate_pass = bool(np.isfinite(gate_err) and abs(gate_err) < args.gate_hz)

    print("\n--- gate ---")
    print("  estimator : spectral centroid (median over windows)")
    print("  reference : %s  (%s)" % (gate_ref_name, args.scatterer))
    print("  median |err| = %.3f Hz  (gate < %.2f Hz)" % (abs(gate_err), args.gate_hz))
    print("  RESULT: %s" % ("PASS" if gate_pass else "FAIL"))
    if args.scatterer == "mesh":
        print("  note: centroid-vs-analytic median = %+.3f Hz is the PHYSICAL "
              "Doppler spread of the extended clothed scatterer, not a pipeline error."
              % med_cent_an)

    result = {
        "tool": "t15_doppler_gate",
        "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "commit": git_commit(),
        "backend": backend_info(),
        "params": vars(args),
        "lambda_m": LAMBDA,
        "references_hz": {"analytic": ref_analytic,
                          "native_energy_weighted": ref_native_e,
                          "native_field_weighted": ref_native_f},
        "extraction_full_series_hz": ext,
        "windowed_median_error_hz": {
            "centroid_vs_analytic": med_cent_an,
            "centroid_vs_analytic_mad": mad_cent_an,
            "centroid_vs_nativeE": med_cent_ne,
            "centroid_vs_nativeE_mad": mad_cent_ne,
            "peak_vs_analytic": med_peak_an,
            "phase_median_vs_analytic": med_phmed_an,
            "n_windows": len(bounds),
        },
        "gate": {"estimator": "centroid_median", "reference": gate_ref_name,
                 "median_err_hz": gate_err, "threshold_hz": args.gate_hz,
                 "pass": gate_pass},
    }

    if args.out:
        os.makedirs(args.out, exist_ok=True)
        with open(os.path.join(args.out, "t15_result.json"), "w") as fh:
            json.dump(result, fh, indent=2)
        np.savez(os.path.join(args.out, "t15_timeseries.npz"),
                 h=h, fs=fs, native_e=data["native_e"], native_f=data["native_f"],
                 n_human=data["n_human"], analytic=data["analytic"],
                 positions=data["positions"], speed=data["speed"])
        # human-readable CSV of the per-sample series
        with open(os.path.join(args.out, "t15_timeseries.csv"), "w") as fh:
            fh.write("t_s,re_h,im_h,n_human,analytic_hz,native_e_hz,native_f_hz,"
                     "pos_x,pos_y,pos_z\n")
            for i in range(len(h)):
                fh.write("%.4f,%.6e,%.6e,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n" % (
                    i / fs, h[i].real, h[i].imag, int(data["n_human"][i]),
                    data["analytic"][i], data["native_e"][i], data["native_f"][i],
                    data["positions"][i][0], data["positions"][i][1],
                    data["positions"][i][2]))
        print("\nwrote results to %s" % args.out)

    return 0 if gate_pass else 1


if __name__ == "__main__":
    sys.exit(main())