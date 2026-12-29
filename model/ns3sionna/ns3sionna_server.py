import sionna.rt  # Must run before importing Mitsuba so Sionna selects its RT backend.

import os
import fcntl
import argparse
import json
import numpy as np
import time
import GPUtil
import zmq
import gc

from common import message_pb2
from random_streams import resolve_randomness, mobility_rng
from common.message_debug import *

from collections import deque
from copy import deepcopy
import warnings

import mitsuba as mi
import drjit as dr
import math
from millify import millify

from mimo_data_contract import (ResourceLimits, lookahead_depth, array_ports,
                                RX_ARRAY_DEFAULTS, TX_ARRAY_DEFAULTS,
                                append_cfr_to_message, append_user_channel_identity,
                                extract_link_cfr,
                                normalize_link_cfr, resolve_array_config,
                                resolve_node_orientation,
                                validate_multi_user_snapshot)
from passive_irs import PassiveIrs, SPEED_OF_LIGHT, visible_cells

from ns3sionna_utils import subcarrier_frequencies, compute_coherence_time, SECOND, MILLISECOND, coherence_from_velocities, \
    MAX_COHERENCE_TIME

from sionna.rt import (load_scene, Camera, Transmitter, Receiver, PlanarArray,
                       PathSolver, load_mesh, SceneObject, RadioMaterial,
                       ITURadioMaterial)
from sionna.rt.radio_materials.itu import ITU_MATERIALS_PROPERTIES
from sionna.rt.constants import INVALID_SHAPE

# import mobility models
from mobility import *

# Passive scatterers (device-free localization subproject). Passive objects
# are non-radio meshes (e.g. a clothed person) that only reflect/scatter/absorb
# rays; they never become TX/RX nodes. IDs >= PASSIVE_OBJECT_ID_MIN keep them
# clearly separated from radio node IDs (helper and server enforce this).
PASSIVE_OBJECT_ID_MIN = 1_000_000
HUMAN_BODY_MATERIAL_NAME = "human_body"
# Effective material parameters of a CLOTHED human at WiFi frequencies,
# validated end-to-end against the walk-mesh RT simulation (28/28 checks,
# see doc/device-free-localization.md and the human-mesh Sionna walk test):
# bulk dielectric properties of the lossy-dielectric body (order of magnitude
# from tissue data, Gabriel et al.) plus a thick, strongly diffusive textile
# layer that suppresses specular artifacts of smooth meshes.
HUMAN_BODY_MATERIAL_PARAMS = {
    "relative_permittivity": 40.0,
    "conductivity": 2.0,           # S/m
    "thickness": 0.25,             # m, effective lossy textile/body layer
    "scattering_coefficient": 1.0,
    "scattering_pattern": "lambertian",
}

# Walk-animation support for passive objects (see doc/device-free-localization.md).
# Token inside a manifest's files.frames_dir that is replaced by the zero-
# padded frame index, e.g. "frames/frame_####.ply" -> "frames/frame_0007.ply".
PASSIVE_ANIMATION_FRAME_TOKEN = "####"
# Baked into every animation frame at load time: the exported mesh faces -Y
# (Z-up, left = +X); a +90-degree rotation about z maps the forward axis -Y
# to +X, matching the heading convention of the passive-object placement code.
PASSIVE_ANIMATION_FORWARD_ROTATION = np.array([[0.0, -1.0, 0.0],
                                               [1.0, 0.0, 0.0],
                                               [0.0, 0.0, 1.0]])


def animation_interpolated_vertices(frames, stride_m, distance_m):
    '''
    Interpolate the pose frames of a walk animation for a traveled distance.

    The gait phase is coupled to the distance traveled along the waypoints
    (one gait period = one stride of ``stride_m`` meters), so the feet do not
    slip and the phase freezes during waypoint pauses. All frames share one
    topology, so adjacent poses are linearly interpolated (sub-frame smooth).

    :param frames: (N, V, 3) array of N pose frames with V vertices each
    :param stride_m: distance [m] per gait period (one loop of frames)
    :param distance_m: cumulative traveled distance [m] (>= 0)
    :returns: (V, 3) interpolated vertex positions
    '''
    frames = np.asarray(frames, dtype=np.float64)
    if frames.ndim != 3 or frames.shape[0] < 2:
        raise ValueError(f"Animation frames must be a (N>=2, V, 3) array, got shape {frames.shape}")
    if not np.isfinite(stride_m) or stride_m <= 0.0:
        raise ValueError(f"Animation stride must be finite and > 0, got {stride_m}")
    if not np.isfinite(distance_m) or distance_m < 0.0:
        raise ValueError(f"Animation distance must be finite and >= 0, got {distance_m}")
    n_frames = frames.shape[0]
    phase = (distance_m / stride_m) * n_frames
    phase %= n_frames  # seamless loop; Python's modulo keeps it in [0, n_frames)
    lower_index = int(math.floor(phase)) % n_frames
    upper_index = (lower_index + 1) % n_frames
    weight = phase - math.floor(phase)
    if weight == 0.0:
        return frames[lower_index].copy()
    return (1.0 - weight) * frames[lower_index] + weight * frames[upper_index]

# Runtime-selectable ray-tracing parameter bundles. Port of the tgax-sim
# patches 005/006 (2026-12-24). Mode 1 == the former --rt_fast bundle and
# mode 2 == the former default ("realistic but slow") bundle: values are
# UNCHANGED from this file's historical rt_fast if/else, so applying a preset
# is behaviour-preserving (rt_fast -> mode 1). Mode 3 "ultra" is a NEW
# higher-accuracy bundle tagged ASSUMPTION (no document source; deeper
# multipath depth 7, ultra-samples relaxed 1e7 -> 3e6 because 1e7 x depth 7
# OOMed on the shared H100 -- tgax-sim patch 006; every interaction type on;
# rationale: tgax-sim docs/DECISIONS.md 2026-12-22). Every CSI request
# rebuilds its PathSolver from the env's rt_* attributes, so set_rt_mode()
# takes effect with the next request; the scene is NOT reloaded. Not part of
# the presets (fixed at import time): rt_backend / uses_gpu.
#
# DELIBERATELY NOT PORTED: tgax-sim patch 007 (per-mode rt_max_num_paths_per_src,
# passed to the PathSolver as max_num_paths_per_src). It changes the PathsBuffer
# sizing -- a PHY-behavior change -- and carries an OPEN path-truncation question
# for dense scenes like munich (tgax-sim docs/OPEN_QUESTIONS.md "Mode-2-Default-
# Cap": ~16% of valid paths truncated at cap 1e6 on munich; status OFFEN, "do not
# change without confirmation"). This server therefore keeps passing NO cap to
# the PathSolver, so Sionna's implicit default (1e6/source) still applies
# unchanged. rt_max_num_paths_per_src is absent -> the dashboard reports it
# honestly as "—" (no fabricated value).
RT_PRESETS = {
    1: {"name": "fast",
        "rt_max_depth": 3,                # very small
        "rt_samples_per_src": 10 ** 6,
        "rt_los": True,                   # include the direct LOS path
        "rt_specular_reflection": True,   # can rays bounce off surfaces?
        "rt_diffuse_reflection": False,
        "rt_refraction": True,            # can rays pass through materials?
        "rt_synthetic_array": False,      # True: one ray trace per array (fast, analytical per-element)
        "rt_diffraction": False,          # costly
        "rt_edge_diffraction": False,     # rays that bend around edges
        "rt_diffraction_lit_region": False},  # higher physical accuracy (mmWave/THz)
    2: {"name": "normal",
        "rt_max_depth": 5,                # sufficient even for rich multipath
        "rt_samples_per_src": 10 ** 6,
        "rt_los": True,
        "rt_specular_reflection": True,
        "rt_diffuse_reflection": True,
        "rt_refraction": True,
        "rt_synthetic_array": False,
        "rt_diffraction": True,           # costly
        "rt_edge_diffraction": True,
        "rt_diffraction_lit_region": True},
    3: {"name": "ultra",                  # ASSUMPTION bundle (see DECISIONS.md)
        # 3e6 (not 1e7): 1e7 x depth 7 OOMed on the shared H100 (~8 GiB gather
        # in sb_deterministic; tgax-sim patch 006, human decision 2026-12-22).
        # 3e6 keeps the depth-7 multipath advantage over mode 2.
        "rt_max_depth": 7,
        "rt_samples_per_src": 3 * 10 ** 6,
        "rt_los": True,
        "rt_specular_reflection": True,
        "rt_diffuse_reflection": True,
        "rt_refraction": True,
        "rt_synthetic_array": False,
        "rt_diffraction": True,
        "rt_edge_diffraction": True,
        "rt_diffraction_lit_region": True},
}

_RT_PRESET_ATTRS = ("rt_max_depth", "rt_samples_per_src", "rt_los",
                    "rt_specular_reflection", "rt_diffuse_reflection",
                    "rt_refraction", "rt_synthetic_array", "rt_diffraction",
                    "rt_edge_diffraction", "rt_diffraction_lit_region")

# drjit CUDA arrays are indexed with 32-bit integers: one array with more
# than 2^32 entries cannot be constructed ("jit_var_literal(): tried to
# create an array with N entries, which exceeds the limit of 2^32 ==
# 4294967296 entries"). The deterministic candidate generator (sionna.rt
# sb_deterministic) allocates exactly
#     max_depth * samples_per_src * num_sources * num_targets
# entries for its candidate-hash array, where num_sources is 1 (the fixed TX
# of the LAH path) and num_targets is look_ahead * receiver_count (one RX
# placement per look-ahead state and receiver). Verified against sionna
# 2.2.0 and the 2026-12-25 Munich demo rejection: preset ultra with 256
# look-ahead states and 1 receiver needs 256 * 3e6 * 7 = 5,376,000,000 >
# 2^32. The worker rejects such a request only after a full timeout /
# restart / replay cycle, which tears the session down and aborts the ns-3
# client; _clamp_lookahead_depth therefore reduces the effective depth
# instead so the simulation keeps running (one warning per session).
DRJIT_CUDA_INDEX_LIMIT = 2 ** 32


class LahIndexLimitError(RuntimeError):
    """A LAH request cannot fit the backend's flat-array index limit.

    Raised when even a single look-ahead state exceeds the limit (too many
    parallel receivers for the active RT preset -- clamping cannot save the
    request), or as a backstop if the clamp formula ever drifts from the
    solver's allocation. Typed and actionable instead of a cryptic drjit
    dump from deep inside the worker.
    """


def clamp_lookahead_depth(look_ahead, receiver_count, samples_per_src, max_depth,
                          index_limit=DRJIT_CUDA_INDEX_LIMIT):
    """Largest look-ahead depth whose solver allocation fits ``index_limit``.

    Pure function (no scene, no GPU, injectable limit) so the arithmetic is
    unit-testable on CPU. The candidate-hash array holds
    ``max_depth * samples_per_src * num_sources * num_targets`` entries with
    ``num_sources == 1`` and ``num_targets == look_ahead * receiver_count``
    (see DRJIT_CUDA_INDEX_LIMIT), so the request fits iff
    ``look_ahead * receiver_count * samples_per_src * max_depth <= index_limit``.

    Returns ``(effective_depth, clamped)``; ``clamped`` is True iff the depth
    was reduced. Raises ``LahIndexLimitError`` if even one state per receiver
    exceeds the limit, or if the clamped batch would still be over it (the
    latter is unreachable with the current formula and guards against drift).
    """
    if look_ahead <= 0 or receiver_count <= 0:
        raise ValueError("Look-ahead clamping needs positive depth and receivers")
    if samples_per_src <= 0 or max_depth <= 0:
        raise ValueError("Look-ahead clamping needs positive samples_per_src and max_depth")
    per_target = samples_per_src * max_depth
    # Total look-ahead states (depth x receivers) that fit the index limit,
    # then the depth per receiver (floor, conservative).
    max_depth_per_rx = (index_limit // per_target) // receiver_count
    if max_depth_per_rx < 1:
        raise LahIndexLimitError(
            f"A single look-ahead state exceeds the {index_limit:,}-entry index "
            f"limit: {receiver_count} receiver(s) x {samples_per_src:,} "
            f"samples/source x max depth {max_depth} needs "
            f"{receiver_count * per_target:,} entries. Reduce the RT preset "
            f"(samples_per_src / max_depth) or the number of parallel links.")
    effective = min(look_ahead, max_depth_per_rx)
    if effective * receiver_count * per_target > index_limit:
        # Unreachable with the allocation formula above; keep as a typed
        # backstop so a future solver change fails cleanly, not in drjit.
        raise LahIndexLimitError(
            f"LAH clamping formula drifted from the solver allocation: "
            f"{effective} depth x {receiver_count} receiver(s) x "
            f"{per_target:,} entries/state exceeds the {index_limit:,}-entry "
            f"index limit.")
    return effective, effective < look_ahead


class SionnaEnv:

    # just compute the given single point-to-point channel
    MODE_P2P        = 1
    # extend the given P2P channel to include all receivers to take broadcast nature of wireless into account
    MODE_P2MP       = 2
    # compute also future channels; used only if the transmitter is static (receivers are mobile)
    MODE_P2MP_LAH   = 3
    MOBILITY_EPS = 1e-9
    MOBILITY_NUDGE = 1e-7
    MAX_MOBILITY_BOUNCES = 256

    """
    This class represents the Sionna component of ns3sionna. It represents the environment where the node
    placement, mobility is controlled from the client component of ns3sionna. For IPC ZMQ is used.

    author: Pilz, Zubow
    """
    def __init__(self, model_folder='./models/', rt_fast=False, default_mode=MODE_P2P,
                 rt_max_parallel_links=256, est_csi=True, VERBOSE=True,
                 CHECKS_ENABLED=True, equidistant_walk_steps=0,
                 mobility_bbox_margin=1.0, mobility_bbox_enabled=False, resource_limits=None,
                 mobility_history_limit=1024, rt_mode=None, rt_samples_per_src=None,
                 rt_max_depth=None):
        if type(mobility_history_limit) is not int or mobility_history_limit < 0:
            raise ValueError("mobility_history_limit must be a nonnegative integer")
        self.mobility_history_limit = mobility_history_limit
        self._lookahead_current_states = 0
        self._lookahead_peak_states = 0
        self._prediction_nodes = 0
        # One LAH index-limit warning per session (see _clamp_lookahead_depth).
        self._lah_depth_clamp_warned = False
        self.resource_limits = resource_limits or ResourceLimits()
        self.model_folder = model_folder
        self.rt_fast = rt_fast
        # RT parameter bundle (port of tgax-sim patches 005/006): 1=fast,
        # 2=normal (default), 3=ultra. --rt_fast keeps its historical meaning
        # (mode 1); an explicit rt_mode argument takes precedence over it. The
        # mode-1 / mode-2 bundles are value-identical to the former rt_fast
        # if/else above, so this refactor is behaviour-preserving.
        self.rt_mode = int(rt_mode) if rt_mode is not None else (1 if rt_fast else 2)
        self._apply_rt_preset(self.rt_mode)
        if rt_samples_per_src is not None:
            self.rt_samples_per_src = rt_samples_per_src
        if rt_max_depth is not None:
            self.rt_max_depth = rt_max_depth

        # default mode
        self.default_mode = default_mode

        # maximum number of parallel computations (needed to fit GPU)
        self.rt_max_parallel_links = rt_max_parallel_links

        # estimate small-scale fading
        self.est_csi = est_csi

        print(f'Init ns3sionna with rt_fast={rt_fast}, rt_mode={self.rt_mode} '
              f'({RT_PRESETS[self.rt_mode]["name"]}), est_csi={est_csi}')

        self.VERBOSE = VERBOSE
        self.CHECKS_ENABLED = CHECKS_ENABLED

        # Sionna RT 2.x selects a CUDA or LLVM Mitsuba variant during import.
        self.rt_backend = mi.variant()
        self.uses_gpu = self.rt_backend is not None and self.rt_backend.startswith("cuda")

        if self.uses_gpu:
            print("Using GPU ray-tracing backend:", self.rt_backend)
        else:
            print("Using CPU ray-tracing backend:", self.rt_backend)

        self.disp_r = 10
        # storing information about every node under simulation
        self.node_info = {}
        # passive scatterers (e.g. people): id -> {mobility, object, ...};
        # initialized by _init_passive_objects() from the SimInitMessage
        self.passive_objects = {}
        self._passive_materials = {}
        self._passive_gt_file = None
        self.resume_passive_ground_truth = False
        self.passive_irs = None
        self.last_irs_update = None
        # all node which are currently placed on the scene
        self.placed_radio_node_names = []

        self.equidistant_walk_steps = int(equidistant_walk_steps)
        if self.equidistant_walk_steps < 0:
            raise ValueError("equidistant_walk_steps must be non-negative")
        self.absolute_time_mobility = self.equidistant_walk_steps > 0
        self.mobility_bbox_margin = float(mobility_bbox_margin)
        if self.mobility_bbox_margin < 0:
            raise ValueError("mobility_bbox_margin must be non-negative")
        self.mobility_bbox_enabled = bool(mobility_bbox_enabled)
        self.mobility_bounds = None

    def _apply_rt_preset(self, mode):
        """Copy the RT_PRESETS[mode] bundle onto the rt_* attributes."""
        preset = RT_PRESETS[mode]
        for attr in _RT_PRESET_ATTRS:
            setattr(self, attr, preset[attr])

    def set_rt_mode(self, mode):
        """Switch the RT parameter bundle at runtime (port of tgax-sim patch 005).

        mode: 1=fast, 2=normal, 3=ultra (keys of RT_PRESETS). Takes effect
        with the NEXT CSI request: every request rebuilds its PathSolver from
        the current rt_* attributes (see _compute_cfr_via_position and the
        P2MP_LAH path); the scene is NOT reloaded. Thread-safety: attribute
        writes are atomic under the GIL; a request already in flight keeps
        the previous bundle. Returns the effective bundle (confirmation for
        the caller, e.g. the dashboard control endpoint).

        NOTE: this does NOT touch max_num_paths_per_src (tgax-sim patch 007 is
        deliberately not ported -- see the RT_PRESETS comment); the PathSolver
        keeps Sionna's implicit default cap.
        """
        # Strict: accept int or numeric string only. Non-integer numbers
        # (e.g. 2.7) are rejected instead of silently truncated, and bool
        # is rejected (True would otherwise mean mode 1).
        if isinstance(mode, bool):
            raise ValueError(f"rt_mode must be one of {sorted(RT_PRESETS)}, got {mode!r}")
        if isinstance(mode, str):
            try:
                mode = int(mode)
            except ValueError:
                raise ValueError(f"rt_mode must be one of {sorted(RT_PRESETS)}, got {mode!r}")
        elif not isinstance(mode, int):
            raise ValueError(f"rt_mode must be one of {sorted(RT_PRESETS)}, got {mode!r}")
        if mode not in RT_PRESETS:
            raise ValueError(f"rt_mode must be one of {sorted(RT_PRESETS)}, got {mode}")
        self.rt_mode = mode
        self._apply_rt_preset(mode)
        print(f"[rt_mode] switched to mode {mode} ({RT_PRESETS[mode]['name']}): "
              f"max_depth={self.rt_max_depth}, samples_per_src={self.rt_samples_per_src}, "
              f"diffuse_reflection={self.rt_diffuse_reflection}, "
              f"diffraction={self.rt_diffraction}, edge_diffraction={self.rt_edge_diffraction}, "
              f"diffraction_lit_region={self.rt_diffraction_lit_region}", flush=True)
        return dict(RT_PRESETS[mode])

    def init_simulation_env(self, sim_init_msg):
        '''
        Initializes the Sionna environment
        :param sim_init_msg: the received ZMQ message
        :return: (success, error_msg)
        '''
        if self.VERBOSE:
            print_sim_init(sim_init_msg)

        try:
            self.randomness = resolve_randomness(sim_init_msg)
        except ValueError as error:
            return False, str(error)

        # Load the sionna scene
        filepath = os.path.join(self.model_folder, sim_init_msg.scene_fname)
        try:
            self.scene = load_scene(filepath)
        except Exception as e:
            return False, "Failed to load scene file in: " + filepath + ", error: " + str(e)

        self.bbox = self.scene.mi_scene.bbox()
        self._init_mobility_bounds()

        if self.VERBOSE:
            # show some stats about the scene
            dx = self.bbox.max.x - self.bbox.min.x
            dy = self.bbox.max.y - self.bbox.min.y
            dz = self.bbox.max.z - self.bbox.min.z
            print(f'Scenario with dx={dx:.2f}, dy={dy:.2f}, dz={dz:.2f}')

        # set mode/submode if valid
        if sim_init_msg.mode > -1:
            self.mode = sim_init_msg.mode
        else:
            self.mode = self.default_mode # default mode

        # todo: use submode
        if sim_init_msg.sub_mode > -1:
            self.sub_mode = sim_init_msg.sub_mode
        else:
            self.sub_mode = self.rt_max_parallel_links

        self.time_evo_model = sim_init_msg.time_evo_model

        # Set scene parameters
        self.scene.frequency = sim_init_msg.frequency * 1e6
        self.scene.bandwidth = sim_init_msg.channel_bw * 1e6 # max channel bandwidth

        self.fc = sim_init_msg.frequency * 1e6
        self.fft_size = sim_init_msg.fft_size  # max FFT size
        # The protobuf value is in milliseconds; keep all internal times in ns.
        # Zero selects the normal dynamic coherence-time calculation.
        self.fixed_coherence_time_ns = sim_init_msg.fixed_coherence_time_ms * MILLISECOND
        self.subcarrier_spacing = sim_init_msg.subcarrier_spacing # in Hz

        print(f'Operating in mode: {self.mode}, sub_mode: {self.sub_mode}, time_evo_model: {self.time_evo_model}'
              f', fc: {sim_init_msg.frequency} MHz, B: {sim_init_msg.channel_bw} MHz, FFT size: {self.fft_size}')

        # Missing messages deliberately reproduce the legacy 1x1 settings.
        tx_array_msg = sim_init_msg.tx_array if sim_init_msg.HasField("tx_array") else None
        rx_array_msg = sim_init_msg.rx_array if sim_init_msg.HasField("rx_array") else None
        tx_array_config = resolve_array_config(tx_array_msg, TX_ARRAY_DEFAULTS)
        rx_array_config = resolve_array_config(rx_array_msg, RX_ARRAY_DEFAULTS)
        self.rx_array_config = rx_array_config

        self.tx_array_config = tx_array_config
        self.resource_limits.channel(self.fft_size, array_ports(rx_array_config),
                                     array_ports(tx_array_config))
        self.passive_irs = None
        self.last_irs_update = None
        if sim_init_msg.HasField("passive_irs"):
            if (self.mode not in (self.MODE_P2P, self.MODE_P2MP, self.MODE_P2MP_LAH)
                    or self.time_evo_model != "position"):
                return False, "Passive IRS requires position-based P2P, P2MP or lookahead"
            for config in (tx_array_config, rx_array_config):
                if config["pattern"] != "iso" or config["polarization"] != "V":
                    return False, "Passive IRS requires copolarized isotropic iso/V arrays"
            self.passive_irs = PassiveIrs(sim_init_msg.passive_irs)
        if self.mode == SionnaEnv.MODE_P2MP_LAH:
            lookahead_depth(self.sub_mode, len(sim_init_msg.nodes) - 1)

        self.scene.tx_array = PlanarArray(**tx_array_config)
        self.scene.rx_array = PlanarArray(**rx_array_config)

        # Subcarrier frequencies
        self.frequencies = subcarrier_frequencies(num_subcarriers=self.fft_size, subcarrier_spacing=self.subcarrier_spacing)

        # Set the random seed for reproducibility
        np.random.seed(self.randomness["mobility_seed"])
        self.my_seed = self.randomness["rt_seed"]

        # configure mobility models
        self._init_mobility(sim_init_msg)

        # load passive scatterer meshes (e.g. people) and their server-side
        # waypoint mobility; validates the passive-object configuration
        self._init_passive_objects(sim_init_msg, os.path.dirname(filepath))

        # for mode 3 if only constant speed model supported
        if self.mode == SionnaEnv.MODE_P2MP_LAH:
            speed_arr = []
            for node_id in list(self.node_info.keys()):
                if isinstance(self.node_info[node_id], RandomWalkMobility):
                    if self.node_info[node_id].speed != RandomWalkMobility.SPEED_CONSTANT:
                        warnings.warn(f"Only constant speed model is supported when using mode P2MP(LAH); switching to mode P2P.", UserWarning)
                        self.mode = SionnaEnv.MODE_P2MP
                        break
                    else:
                        speed_arr.append(self.node_info[node_id].speed_params[0])
            # compute coherence time assuming worst case: fastest nodes move away from each other
            speed_arr.sort(reverse=True)
            if len(speed_arr) >= 2:
                self.chan_coh_time_mode3 = compute_coherence_time(speed_arr[0] + speed_arr[1], self.fc, model='rappaport2')
            elif len(speed_arr) == 1:
                self.chan_coh_time_mode3 = compute_coherence_time(speed_arr[0], self.fc, model='rappaport2')
            else:
                self.chan_coh_time_mode3 = MAX_COHERENCE_TIME

            print(f'Running mode=3 w/ Tc: {self.chan_coh_time_mode3/1e6}ms')

        # set current sim time to 0ns
        self.sim_time = 0

        return True, "OK"

    def _apply_irs_focus(self, focus, time_ns):
        target_kind = focus.WhichOneof("target")
        if focus.tx_node not in self.node_info:
            raise ValueError("Unknown passive IRS focus transmitter")
        if target_kind == "rx_node":
            if focus.rx_node not in self.node_info:
                raise ValueError("Unknown passive IRS focus receiver")
        elif target_kind != "point":
            raise ValueError("Passive IRS focus requires a receiver node or target point")

        endpoints = {focus.tx_node}
        if target_kind == "rx_node":
            endpoints.add(focus.rx_node)
        if any(attachment["node_id"] in endpoints for entry in self.passive_objects.values()
               for attachment in entry["attachments"]):
            raise ValueError("IRS focus on attached radio links is not supported; use an explicit phase profile")

        # A rejected focus must preserve the committed poses, histories and RNG.
        committed = self.node_info
        rng_state = np.random.get_state()
        self.node_info = deepcopy(committed)
        try:
            node_ids = sorted(self.node_info)
            if self.absolute_time_mobility:
                self._update_nodes_to_time(time_ns, node_ids)
            else:
                for node_id in node_ids:
                    node = self.node_info[node_id]
                    if isinstance(node, WaypointMobility):
                        node.update_to_time(time_ns)
                    elif node.last_update < time_ns:
                        self._walk(node_id, time_ns - node.last_update, start_time=node.last_update)
            tx = self.node_info[focus.tx_node].pos
            if target_kind == "rx_node":
                target = self.node_info[focus.rx_node].pos
            else:
                target = [focus.point.x_m, focus.point.y_m, focus.point.z_m]
            phases = self.passive_irs.focus_phases(tx, target, self.fc, focus.phase_offset_rad)
            self.passive_irs.set_phase_profile(phases)
        except Exception:
            self.node_info = committed
            np.random.set_state(rng_state)
            raise
        self.sim_time = time_ns

    def update_irs_profile(self, request, reply):
        """Apply explicit phases or focus using poses at the ns-3 event time."""
        ack = reply.irs_profile_update_ack
        previous = self.last_irs_update
        ack.revision = previous.revision if previous is not None else 0
        if previous is not None and request == previous:
            return  # Idempotent retry of the currently active revision.
        try:
            if self.passive_irs is None:
                raise ValueError("No passive IRS is configured")
            if request.revision != ack.revision + 1:
                raise ValueError("Passive IRS update must use the next revision")
            if (request.time_ns < self.sim_time
                    or (previous is not None and request.time_ns < previous.time_ns)):
                raise ValueError("Passive IRS update predates the committed simulation time or profile")
            if request.HasField("focus"):
                if request.phase_rad:
                    raise ValueError("Passive IRS update must use focus or explicit phases")
                self._apply_irs_focus(request.focus, request.time_ns)
            else:
                self.passive_irs.set_phase_profile(request.phase_rad)
        except ValueError as error:
            ack.error_msg = str(error)
        else:
            self.last_irs_update = message_pb2.IrsProfileUpdate()
            self.last_irs_update.CopyFrom(request)
            ack.revision = request.revision

    def restore_irs_profile(self, payload, phases):
        """Restore accepted phases directly; a focus stays fixed at its original time."""
        self.passive_irs.set_phase_profile(phases)
        self.last_irs_update = message_pb2.IrsProfileUpdate.FromString(payload)


    @staticmethod
    def _scalar_to_float(value):
        if hasattr(value, "numpy"):
            value = value.numpy()
        return float(np.asarray(value).reshape(-1)[0])


    def _init_mobility_bounds(self):
        self.mobility_bounds = None
        if not self.mobility_bbox_enabled:
            return

        margin = self.mobility_bbox_margin
        xmin = self._scalar_to_float(self.bbox.min.x) - margin
        xmax = self._scalar_to_float(self.bbox.max.x) + margin
        ymin = self._scalar_to_float(self.bbox.min.y) - margin
        ymax = self._scalar_to_float(self.bbox.max.y) + margin
        bounds = (xmin, xmax, ymin, ymax)
        if not all(math.isfinite(value) for value in bounds) or xmin >= xmax or ymin >= ymax:
            raise ValueError(f"Invalid scene bounding box for mobility: {bounds}")
        self.mobility_bounds = bounds


    def _next_bbox_hit(self, pos, direction, max_distance):
        if self.mobility_bounds is None:
            return None

        xmin, xmax, ymin, ymax = self.mobility_bounds
        candidates = []
        for axis, lower, upper in ((0, xmin, xmax), (1, ymin, ymax)):
            component = direction[axis]
            if abs(component) <= self.MOBILITY_EPS:
                continue
            boundary = upper if component > 0 else lower
            distance = (boundary - pos[axis]) / component
            if -self.MOBILITY_EPS <= distance <= max_distance + self.MOBILITY_EPS:
                candidates.append((max(0.0, distance), axis))

        if not candidates:
            return None
        hit_distance = min(distance for distance, _ in candidates)
        hit_axes = [axis for distance, axis in candidates
                    if abs(distance - hit_distance) <= self.MOBILITY_NUDGE]
        return hit_distance, hit_axes


    def _update_nodes_to_time(self, target_time, node_ids):
        if not self.absolute_time_mobility:
            dt = target_time - self.sim_time
            for node_id in node_ids:
                node = self.node_info[node_id]
                if isinstance(node, WaypointMobility):
                    # Analytic and monotonic: advance directly to the target
                    # time (no equidistant stepping, no wall reflection).
                    node.update_to_time(target_time)
                else:
                    self._walk(node_id, dt)
            return

        for node_id in node_ids:
            node = self.node_info[node_id]
            if isinstance(node, WaypointMobility):
                node.update_to_time(target_time)
                continue
            while node.last_update < target_time:
                next_tick = ((node.last_update // self.equidistant_walk_steps) + 1) * self.equidistant_walk_steps
                step_end = min(target_time, next_tick)
                self._walk(node_id,
                           step_end - node.last_update,
                           start_time=node.last_update,
                           allow_velocity_change=step_end == next_tick)
                node = self.node_info[node_id]


    def _make_mobility_rng(self, node_id):
        # Legacy inputs retain their original node generator exactly.
        mapping = getattr(self, "randomness", {"mobility_seed": self.my_seed})
        return mobility_rng(mapping, node_id)


    def _check_batch_budget(self, receivers, depth=1):
        config = self.rx_array_config
        identity_bytes = len(config["pattern"].encode()) + len(config["polarization"].encode())
        return self.resource_limits.plan(self.fft_size, array_ports(config),
            array_ports(self.tx_array_config), receivers, depth, identity_bytes, self.est_csi)

    def compute_cfr(self, csi_req, reply_wrapper):

        if self.last_irs_update is not None and csi_req.time < self.last_irs_update.time_ns:
            raise ValueError("Channel request predates the active passive IRS profile")

        tx_node_id = csi_req.tx_node
        rx_node_id = csi_req.rx_node

        if self.mode == SionnaEnv.MODE_P2MP_LAH:
            if isinstance(self.node_info[tx_node_id], RandomWalkMobility) and isinstance(self.node_info[rx_node_id], ConstantMobility):
                # Exploit channel reciprocity - swap mobile TX with static RX
                csi_req.tx_node = rx_node_id
                csi_req.rx_node = tx_node_id

        # check if mode 3 can be used
        if self.mode == SionnaEnv.MODE_P2MP_LAH and isinstance(self.node_info[tx_node_id], ConstantMobility):
            # mode=3 is feasible if TX is fixed
            return self.compute_cfr_with_lookahead(csi_req, reply_wrapper)
        else:
            req_mode = self.mode
            # mode=1/2 or if TX node is mobile
            if self.mode == SionnaEnv.MODE_P2MP_LAH:
                req_mode = SionnaEnv.MODE_P2MP
                print(f'Fallback to mode={req_mode} as TX node is mobile')

            return self.compute_cfr_classic(csi_req, reply_wrapper, req_mode)


    def mobility_storage_statistics(self):
        """Retained history and transient pose-array bytes, excluding Python/RNG/RT overhead."""
        nodes = getattr(self, "_lookahead_committed_nodes", self.node_info)
        histories = {str(node_id): node.history_statistics() for node_id, node in nodes.items()}
        states = getattr(self, "_lookahead_current_states", 0)
        prediction_nodes = getattr(self, "_prediction_nodes", 0)
        return {"nodes": histories, "history_entries": sum(n["entries"] for n in histories.values()),
                "history_bytes": sum(n["bytes"] for n in histories.values()),
                "lookahead_states": states, "lookahead_bytes": 48 * states,
                "peak_lookahead_states": getattr(self, "_lookahead_peak_states", 0),
                "prediction_nodes": prediction_nodes, "prediction_bytes": 48 * prediction_nodes}


    def _clamp_lookahead_depth(self, look_ahead, receiver_count):
        """Effective LAH depth for this request under the backend index limit.

        GPU (CUDA) backends index drjit arrays with 32-bit integers, so an
        over-large look-ahead batch is rejected by the worker only after a
        full timeout / restart / replay cycle, which kills the session and
        aborts the ns-3 client. Clamp the depth to the largest value whose
        candidate-hash array fits 2^32 entries instead: the simulation keeps
        running with a shorter look-ahead horizon (still valid results).
        ``sub_mode`` itself is NOT mutated, so switching back to a cheaper
        preset (e.g. normal) restores the full depth automatically. Warns
        once per session. CPU backends have no 2^32 index limit (memory
        pressure takes the existing worker recovery path), so they are not
        clamped.
        """
        if not self.uses_gpu:
            return look_ahead
        effective, clamped = clamp_lookahead_depth(
            look_ahead, receiver_count, self.rt_samples_per_src, self.rt_max_depth)
        if clamped and not self._lah_depth_clamp_warned:
            self._lah_depth_clamp_warned = True
            needed = (look_ahead * receiver_count * self.rt_samples_per_src
                      * self.rt_max_depth)
            print(f'WARNING: LAH look-ahead depth reduced from {look_ahead} to '
                  f'{effective}: with preset {RT_PRESETS[self.rt_mode]["name"]!r} '
                  f'({self.rt_samples_per_src:,} samples/source, max depth '
                  f'{self.rt_max_depth}) the request would need {needed:,} drjit '
                  f'entries, exceeding the CUDA backend limit of 2^32 = '
                  f'{DRJIT_CUDA_INDEX_LIMIT:,}. The simulation continues with '
                  f'{effective} look-ahead states.', flush=True)
        return effective


    def compute_cfr_with_lookahead(self, csi_req, reply_wrapper):
        """Forecast on history-free clones; every forecast exit restores committed motion."""
        node_ids = sorted(self.node_info)
        depth = lookahead_depth(self.sub_mode, len(node_ids) - 1)
        self._check_batch_budget(len(node_ids) - 1, depth)
        # Commit only motion up to the actual requested timestamp.
        self._update_nodes_to_time(csi_req.time, node_ids)
        self.sim_time = csi_req.time
        committed = self.node_info
        rng_state = np.random.get_state()  # Legacy nodes may use the global generator.
        try:
            self.node_info = {node_id: node.clone_for_prediction()
                              for node_id, node in committed.items()}
            self._lookahead_committed_nodes = committed
            self._prediction_nodes = len(committed)
            return self._compute_cfr_with_lookahead(csi_req, reply_wrapper)
        finally:
            self.node_info = committed
            self.sim_time = csi_req.time
            np.random.set_state(rng_state)
            self._lookahead_current_states = 0
            self._prediction_nodes = 0
            self.__dict__.pop("_lookahead_committed_nodes", None)


    def _compute_cfr_with_lookahead(self, csi_req, reply_wrapper):
        '''
        Compute the requested CFR
        :param csi_req: received CSI request (ZMQ)
        :param reply_wrapper: the response
        '''

        if self.VERBOSE:
            print_csi_request(csi_req)

        tx_node_id = csi_req.tx_node
        rx_node_id = csi_req.rx_node # this rx node must be included in result set
        req_sim_time = csi_req.time # we need CFR at that point in time [ns]

        assert self.time_evo_model == 'position'

        # execute mobility

        # update position of all nodes
        nodes_to_update = sorted(self.node_info)

        # compute look-ahead
        look_ahead = lookahead_depth(self.sub_mode, len(nodes_to_update) - 1)
        # CUDA index-limit guard: clamp the depth before the mobility loop and
        # the PathSolver call so the candidate-hash array fits 2^32 entries
        # (warns once per session; the simulation continues either way).
        look_ahead = self._clamp_lookahead_depth(look_ahead, len(nodes_to_update) - 1)

        print(f'compute CFR to #RX={len(nodes_to_update) - 1} with LAH={look_ahead}')

        # sim future node positions
        lah_time_vec = []
        lah_states = []
        for lah_i in range(look_ahead):
            self._update_nodes_to_time(req_sim_time, nodes_to_update)
            lah_states.append({node_id: (node.pos.copy(), node.velocity.copy())
                               for node_id, node in self.node_info.items() if node_id != tx_node_id})
            self._lookahead_current_states = len(lah_states) * (len(nodes_to_update) - 1)
            self._lookahead_peak_states = max(getattr(self, "_lookahead_peak_states", 0),
                                             self._lookahead_current_states)

            csi_tc_arr = []
            for node_id in nodes_to_update:
                if node_id != tx_node_id:
                    if self.fixed_coherence_time_ns == 0:
                        tc = coherence_from_velocities(self.node_info[node_id].velocity,
                                                        self.node_info[tx_node_id].velocity, self.fc,
                                                        pos_tx=self.node_info[node_id].pos,
                                                        pos_rx=self.node_info[tx_node_id].pos)
                        csi_tc_arr.append(tc)
                    else:
                        csi_tc_arr.append(self.fixed_coherence_time_ns)

            # take the worst case Tc from all RX nodes
            Tc_p2mp = int(np.min(np.asarray(csi_tc_arr)))

            # update time
            self.sim_time = req_sim_time
            lah_time_vec.append(req_sim_time)
            # new req time is old + Tc
            req_sim_time = req_sim_time + Tc_p2mp


        # place TX and RX nodes together with their future positions
        rx_nodes = nodes_to_update
        rx_nodes.remove(tx_node_id)

        self._place_tx_rx_nodes_with_lah(lah_time_vec, tx_node_id, rx_nodes, lah_states)

        # create pathsolver; todo: check reuse
        # Sionna RT 2.2 requires this for repeatable paths at a fixed seed.
        p_solver = PathSolver(deterministic=True)

        # Compute propagation paths
        paths = p_solver(scene=self.scene,
                         max_depth=self.rt_max_depth,
                         samples_per_src=self.rt_samples_per_src,
                         los=self.rt_los,
                         specular_reflection=self.rt_specular_reflection,  # Can rays bounce off surfaces?
                         diffuse_reflection=self.rt_diffuse_reflection,
                         refraction=self.rt_refraction,  # Can rays pass through materials?
                         synthetic_array=self.rt_synthetic_array,
                         diffraction=self.rt_diffraction,  # costly
                         edge_diffraction=self.rt_edge_diffraction,  # rays that bend around edges
                         diffraction_lit_region=self.rt_diffraction_lit_region,  # higher physical accuracy
                         seed=self.my_seed)

        # AZU: sampling_frequency is only used if num_time_steps > 1
        # a: shape [num_rx, num_rx_ant, num_tx, num_tx_ant, num_paths, num_time_steps],
        a, tau = paths.cir(sampling_frequency=1e9, normalize_delays=False, out_type="numpy")

        # shape: [num_rx, num_rx_ant, num_tx, num_tx_ant, num_ofdm_symbols, num_subcarriers]
        h_raw = paths.cfr(frequencies=self.frequencies,
                  sampling_frequency=1.0,  # not used
                  num_time_steps=1,
                  normalize_delays=True,
                  # If set to True, path delays are normalized such that the first path between any pair of
                  # antennas of a transmitter and receiver arrives at tau=0
                  normalize=False,  # Normalize energy
                  out_type="numpy")

        # max single transmitter
        assert h_raw.shape[2] == 1
        num_computed_lnks = h_raw.shape[0]

        # Create ZMQ response
        chan_response = reply_wrapper.channel_state_response
        multi_user_snapshot = self.est_csi and len(rx_nodes) > 1

        Tc_p2mp_lah = []
        for lah_time_idx, lah_time in enumerate(lah_time_vec): # iterate over time
            lah_positions = {node_id: state[0] for node_id, state in lah_states[lah_time_idx].items()}
            lah_velocities = {node_id: state[1] for node_id, state in lah_states[lah_time_idx].items()}
            csi = chan_response.csi.add()
            self._set_irs_revision(csi)

            csi.start_time = lah_time
            # tx node is fixed
            tx_pos = self.node_info[tx_node_id].pos
            csi.tx_node.id = tx_node_id
            csi.tx_node.position.x = tx_pos[0]
            csi.tx_node.position.y = tx_pos[1]
            csi.tx_node.position.z = tx_pos[2]

            # get receiver(s)
            csi_tc_arr = []
            for curr_rx_id, curr_rx_node in enumerate(rx_nodes):

                rx_id = lah_time_idx * len(rx_nodes) + curr_rx_id

                h = extract_link_cfr(h_raw, rx_id)
                lnk_delay, lnk_loss, h_normalized = self._compose_link_channel(
                    tau[rx_id], h, tx_node_id, tx_pos, curr_rx_node, lah_positions[curr_rx_node])

                if self.CHECKS_ENABLED:
                    power_normalized = np.mean(np.abs(h_normalized) ** 2)
                    assert math.isclose(power_normalized, 1.0, rel_tol=1e-3)   # Should be close to 1

                if self.VERBOSE:
                    print(f'{lah_time/1e9}s: {tx_node_id}->{curr_rx_node} lnk_delay = {lnk_delay}ns, wb_loss = {lnk_loss:.3f}dB, CFR shape: {h_normalized.shape}')

                rx_node_info = csi.rx_nodes.add()
                rx_pos = lah_positions[curr_rx_node]
                rx_node_info.id = curr_rx_node
                rx_node_info.position.x = rx_pos[0]
                rx_node_info.position.y = rx_pos[1]
                rx_node_info.position.z = rx_pos[2]
                rx_node_info.delay = lnk_delay
                rx_node_info.wb_loss = lnk_loss

                if self.est_csi:
                    append_cfr_to_message(rx_node_info, self.frequencies, h_normalized, self.resource_limits)
                if multi_user_snapshot:
                    append_user_channel_identity(rx_node_info, curr_rx_node,
                                                 tx_node_id, csi.start_time,
                                                 self.rx_array_config)
                if self.fixed_coherence_time_ns == 0:
                    tc = coherence_from_velocities(lah_velocities[curr_rx_node],
                                                    self.node_info[tx_node_id].velocity, self.fc,
                                                    pos_tx=lah_positions[curr_rx_node],
                                                    pos_rx=self.node_info[tx_node_id].pos)
                else:
                    tc = self.fixed_coherence_time_ns

                rx_node_info.end_time2 = csi.start_time + tc
                csi_tc_arr.append(tc)

            if multi_user_snapshot:
                validate_multi_user_snapshot(csi, self.resource_limits)

            # take the worst case Tc from all RX nodes
            Tc_p2mp = int(np.min(np.asarray(csi_tc_arr)))
            Tc_p2mp_lah.append(Tc_p2mp)
            csi.end_time = csi.start_time + Tc_p2mp - 1 # -1ns to have non-overlapping intervals

        print(f'{self.sim_time / 1e9}s: Computed CSI with Tc: {np.round(np.asarray(Tc_p2mp_lah) / 1e6,2)}ms, #links: {num_computed_lnks}')

        return num_computed_lnks


    def _place_tx_rx_nodes_with_lah(self, lah_time_vec: list, tx_node: int, rx_nodes: list, lah_states=None):
        '''
        Place the given nodes together with their lookahead positions in the scenario
        :param lah_time_vec: time vector containing the lah time vector
        :param tx_node: the transmitting node
        :param rx_nodes: the receiver nodes
        '''

        # remove old tx and rx nodes
        for placed_node in self.placed_radio_node_names:
            self.scene.remove(placed_node)
        self.placed_radio_node_names.clear()

        # only supported if TX is fixed
        fixed_tx_node = isinstance(self.node_info[tx_node], ConstantMobility)
        assert fixed_tx_node

        # Create transmitter
        tx_pos = self.node_info[tx_node].pos
        tx_node_name = "tx"
        tx = Transmitter(name=tx_node_name, position=tx_pos,
                         orientation=self.node_orientations[tx_node], display_radius=self.disp_r)
        self.scene.add(tx)
        self.placed_radio_node_names.append(tx_node_name)

        for lah_time_idx, lah_time in enumerate(lah_time_vec):
            # Create a receiver(s)
            for rx_node_i in rx_nodes:
                rx_node_name = "rx" + str(rx_node_i) + "." + str(lah_time_idx)
                rx_pos = (lah_states[lah_time_idx][rx_node_i][0] if lah_states is not None else
                          self.node_info[rx_node_i].get_pos_at(lah_time))
                rx = Receiver(name=rx_node_name, position=rx_pos,
                              orientation=self.node_orientations[rx_node_i], display_radius=self.disp_r)
                self.scene.add(rx)
                self.placed_radio_node_names.append(rx_node_name)


    def compute_cfr_classic(self, csi_req, reply_wrapper, req_mode):
        '''
        Compute the requested CFR
        :param csi_req: received CSI request (ZMQ)
        :param reply_wrapper: the response
        '''

        if self.VERBOSE:
            print_csi_request(csi_req)

        tx_node_id = csi_req.tx_node
        rx_node_id = csi_req.rx_node # this rx node must be included in result set
        req_sim_time = csi_req.time # we need CFR at that point in time [ns]

        if self.time_evo_model == 'doppler':
            #(lnk_delay, lnk_loss, h_normalized) = self.compute_cfr_via_doppler()
            pass
        else: # position=based
            (rx_nodes, lnk_delay, lnk_loss, h_normalized) = self._compute_cfr_via_position(req_sim_time, tx_node_id, rx_node_id, req_mode)

        # Create ZMQ response
        chan_response = reply_wrapper.channel_state_response
        csi = chan_response.csi.add()
        self._set_irs_revision(csi)

        csi.start_time = self.sim_time
        # tx node info
        tx_pos = self.node_info[tx_node_id].pos
        csi.tx_node.id = tx_node_id
        csi.tx_node.position.x = tx_pos[0]
        csi.tx_node.position.y = tx_pos[1]
        csi.tx_node.position.z = tx_pos[2]

        multi_user_snapshot = self.est_csi and len(rx_nodes) > 1
        csi_tc_arr = []
        # for all rx nodes
        for idx, comp_rx_node_id in enumerate(rx_nodes):
            rx_node_info = csi.rx_nodes.add()
            rx_pos = self.node_info[comp_rx_node_id].pos
            rx_node_info.id = comp_rx_node_id
            rx_node_info.position.x = rx_pos[0]
            rx_node_info.position.y = rx_pos[1]
            rx_node_info.position.z = rx_pos[2]
            rx_node_info.delay = lnk_delay[idx]
            rx_node_info.wb_loss = lnk_loss[idx]

            if self.est_csi:
                append_cfr_to_message(rx_node_info, self.frequencies, h_normalized[idx], self.resource_limits)
            if multi_user_snapshot:
                append_user_channel_identity(rx_node_info, comp_rx_node_id,
                                             tx_node_id, csi.start_time,
                                             self.rx_array_config)

            # compute coherence time: with direction vectors you can compute the radial (projected) relative
            # speed directly and from that the Doppler and coherence time.
            if self.fixed_coherence_time_ns == 0:
                tc = coherence_from_velocities(self.node_info[comp_rx_node_id].velocity,
                                                self.node_info[tx_node_id].velocity, self.fc,
                                                pos_tx=self.node_info[comp_rx_node_id].pos,
                                                pos_rx=self.node_info[tx_node_id].pos)
            else:
                tc = self.fixed_coherence_time_ns
            rx_node_info.end_time2 = tc
            csi_tc_arr.append(tc)

        if multi_user_snapshot:
            validate_multi_user_snapshot(csi, self.resource_limits)

        # take the worst case Tc from all RX nodes
        Tc_p2mp = int(np.min(np.asarray(csi_tc_arr)))

        print(f'{self.sim_time / 1e9}s: Computed CSI with Tc: {round(Tc_p2mp / 1e6,2)}ms, #links: {len(rx_nodes)}')

        csi.end_time = self.sim_time + Tc_p2mp
        return len(rx_nodes)


    def _walk(self, node_id, dt, start_time=None, allow_velocity_change=True):
        """Advance one node by ``dt`` nanoseconds, reflecting at scene and bbox walls."""
        if dt <= 0:
            return

        node = self.node_info[node_id]
        start_time = self.sim_time if start_time is None else start_time
        target_time = start_time + dt
        pos = np.asarray(node.pos, dtype=float).copy()
        velocity = np.asarray(node.velocity, dtype=float).copy()
        speed = np.linalg.norm(velocity)

        if not np.all(np.isfinite(pos)) or not np.all(np.isfinite(velocity)):
            raise ValueError(f"Non-finite mobility state for node {node_id}")
        if speed <= self.MOBILITY_EPS:
            node.update_pos(target_time, pos, velocity, False)
            node.check_set_new_velocity(target_time, 0.0, allow_velocity_change)
            return

        direction = velocity / speed
        distance = speed * dt / 1e9
        initial_distance = distance

        if self.mobility_bounds is not None:
            xmin, xmax, ymin, ymax = self.mobility_bounds
            for axis, (lower, upper) in enumerate(((xmin, xmax), (ymin, ymax))):
                if pos[axis] < lower or pos[axis] > upper:
                    side = -1 if pos[axis] < lower else 1
                    pos[axis] = np.clip(pos[axis], lower + self.MOBILITY_NUDGE,
                                       upper - self.MOBILITY_NUDGE)
                    if direction[axis] * side > 0:
                        direction[axis] *= -1

        bounces = 0
        while distance > self.MOBILITY_EPS:
            bounces += 1
            if bounces > self.MAX_MOBILITY_BOUNCES:
                warnings.warn(f"Node {node_id} exceeded the mobility bounce limit")
                break

            bbox_hit = self._next_bbox_hit(pos, direction, distance)
            ray_distance = distance if bbox_hit is None else min(distance, bbox_hit[0])
            ray = mi.Ray3f(mi.Point3f(pos), mi.Vector3f(direction))
            ray.maxt = mi.Float(ray_distance)
            interaction = self.scene.mi_scene.ray_intersect(
                ray, mi.RayFlags.Minimal, False, True)

            scene_distance = None
            if interaction.is_valid():
                scene_distance = max(float(interaction.t.numpy()[0]), 0.0)
            scene_hit = (scene_distance is not None and
                         (bbox_hit is None or
                          scene_distance < bbox_hit[0] - self.MOBILITY_EPS))

            if scene_hit:
                travelled = min(max(scene_distance - 0.01, 0.0), distance)
                pos += travelled * direction
                distance -= travelled

                normal = np.squeeze(interaction.n.numpy())
                tangent = np.asarray([normal[1], -normal[0], 0.0], dtype=float)
                tangent_norm = np.linalg.norm(tangent)
                if tangent_norm <= self.MOBILITY_EPS:
                    direction = -direction
                else:
                    tangent /= tangent_norm
                    angle = node.get_next_direction_angle()
                    direction = -(direction - 2 * (np.dot(direction, tangent) + angle) * tangent)
                    direction_norm = np.linalg.norm(direction)
                    direction = (-velocity / speed if direction_norm <= self.MOBILITY_EPS
                                 else direction / direction_norm)

                nudge = min(self.MOBILITY_NUDGE, distance)
                pos += nudge * direction
                distance -= nudge
            elif bbox_hit is not None:
                travelled, hit_axes = bbox_hit
                pos += travelled * direction
                distance -= travelled
                for axis in hit_axes:
                    direction[axis] *= -1

                xmin, xmax, ymin, ymax = self.mobility_bounds
                for axis in hit_axes:
                    lower, upper = ((xmin, xmax), (ymin, ymax))[axis]
                    pos[axis] = np.clip(pos[axis], lower + self.MOBILITY_NUDGE,
                                       upper - self.MOBILITY_NUDGE)
            else:
                pos += distance * direction
                distance = 0.0

        velocity = direction * speed
        node.update_pos(target_time, pos, velocity, bounces > 1)
        node.check_set_new_velocity(target_time,
                                    initial_distance - distance,
                                    allow_velocity_change)


    def _place_tx_rx_node(self, tx_node: int, rx_nodes: list):
        '''
        Place the given nodes in the scenario
        :param tx_node: the transmitting node
        :param rx_nodes: the receiver nodes
        '''

        # remove old tx and rx nodes
        for placed_node in self.placed_radio_node_names:
            self.scene.remove(placed_node)
        self.placed_radio_node_names.clear()

        # Create transmitter
        tx_pos = self.node_info[tx_node].pos
        tx_node_name = "tx"
        tx = Transmitter(name=tx_node_name, position=tx_pos,
                         orientation=self.node_orientations[tx_node], display_radius=self.disp_r)
        self.scene.add(tx)
        self.placed_radio_node_names.append(tx_node_name)

        # Create a receiver(s)
        for rx_node_i in rx_nodes:
            rx_node_name = "rx" + str(rx_node_i)
            rx_pos = self.node_info[rx_node_i].pos
            rx = Receiver(name=rx_node_name, position=rx_pos,
                          orientation=self.node_orientations[rx_node_i], display_radius=self.disp_r)
            self.scene.add(rx)
            self.placed_radio_node_names.append(rx_node_name)


    def _extract_link_channel(self, tau_link, h, tx_pos, rx_pos):
        """Keep links without RT paths unreachable, as on the janzabel branch."""
        delays = np.asarray(tau_link)
        valid_delays = delays[np.isfinite(delays) & (delays >= 0)]
        if valid_delays.size and np.any(h):
            loss, normalized = normalize_link_cfr(h, self.resource_limits)
            return int(round(np.min(valid_delays) * 1e9)), loss, normalized

        if not np.all(np.isfinite(h)):
            raise ValueError("CFR contains non-finite coefficients")
        # A finite unit-power placeholder preserves the wire contract and
        # supports SVD with multiple streams. 300 dB loss makes it unreachable;
        # these coefficients do not represent a measured propagation channel.
        placeholder = np.broadcast_to(np.eye(h.shape[0], h.shape[1])[:, :, None], h.shape)
        _, normalized = normalize_link_cfr(placeholder, self.resource_limits)
        delay = int(round(np.linalg.norm(np.asarray(tx_pos) - np.asarray(rx_pos))
                          / 299792458.0 * 1e9))
        warnings.warn(f"No valid Sionna path; using unreachable 300 dB fallback. "
                      f"tx_pos={tx_pos}, rx_pos={rx_pos}", UserWarning)
        return delay, 300.0, normalized

    def _set_irs_revision(self, snapshot):
        if self.passive_irs is not None:
            snapshot.irs_profile_revision = 0 if self.last_irs_update is None else self.last_irs_update.revision

    def _irs_port_positions(self, array, node_id, position):
        orientation = mi.Point3f(self.node_orientations[node_id])
        offsets = array.rotate(SPEED_OF_LIGHT / self.fc, orientation).numpy().T
        return np.asarray(position, dtype=np.float64) + offsets

    def _compose_link_channel(self, delays, h, tx_id, tx_pos, rx_id, rx_pos):
        if self.passive_irs is not None:
            def unobstructed(endpoint, centers):
                return visible_cells(self.scene.mi_scene, endpoint, centers)

            tx_ports = self._irs_port_positions(self.scene.tx_array, tx_id, tx_pos)
            rx_ports = self._irs_port_positions(self.scene.rx_array, rx_id, rx_pos)
            delays, h = self.passive_irs.combine_channel(
                h, delays, self.frequencies, self.fc, tx_ports, rx_ports, unobstructed)
        return self._extract_link_channel(delays, h, tx_pos, rx_pos)


    def _compute_cfr_via_position(self, req_sim_time, tx_node, rx_node, req_mode):
        '''
        Compute the link propagation delay, wideband loss and normalized CFR
        :param req_sim_time: current simulation time
        :param tx_node: the transmitter node id
        :param rx_node: the receiver node id
        :return: (list(rx_node), list(link propagation delay), list(wideband loss), list(normalized CFR))
        '''

        # estimate the node we need to update their position
        if req_mode == SionnaEnv.MODE_P2P:
            nodes_to_update = [tx_node, rx_node] # only TX and RX
        else:
            # both P2MP and P2MP_LAH
            nodes_to_update = sorted(self.node_info)

        self._check_batch_budget(len(nodes_to_update) - 1)
        self._update_nodes_to_time(req_sim_time, nodes_to_update)

        # update time
        self.sim_time = req_sim_time

        # advance passive scatterers (e.g. people) and update their scene
        # transforms before the ray trace; full recompute per request by design
        self._place_passive_objects(req_sim_time)

        # co-move radio nodes attached to a passive object (e.g. a smartphone
        # held by the walking person) with their parent, before TX/RX placement
        self._place_attached_nodes(req_sim_time)

        # place TX and RX
        rx_nodes = nodes_to_update
        rx_nodes.remove(tx_node)
        self._place_tx_rx_node(tx_node, rx_nodes)

        # create pathsolver; todo: check reuse
        # Sionna RT 2.2 requires this for repeatable paths at a fixed seed.
        p_solver = PathSolver(deterministic=True)

        # Compute propagation paths
        paths = p_solver(scene=self.scene,
                         max_depth=self.rt_max_depth,
                         samples_per_src=self.rt_samples_per_src,
                         los=self.rt_los,
                         specular_reflection=self.rt_specular_reflection,  # Can rays bounce off surfaces?
                         diffuse_reflection=self.rt_diffuse_reflection,
                         refraction=self.rt_refraction,  # Can rays pass through materials?
                         synthetic_array=self.rt_synthetic_array,
                         diffraction=self.rt_diffraction,  # costly
                         edge_diffraction=self.rt_edge_diffraction,  # rays that bend around edges
                         diffraction_lit_region=self.rt_diffraction_lit_region,  # higher physical accuracy
                         seed=self.my_seed)

        # AZU: sampling_frequency is only used if num_time_steps > 1
        # a: shape [num_rx, num_rx_ant, num_tx, num_tx_ant, num_paths, num_time_steps],
        a, tau = paths.cir(sampling_frequency=1e9, normalize_delays=False, out_type="numpy")

        # shape: [num_rx, num_rx_ant, num_tx, num_tx_ant, num_ofdm_symbols, num_subcarriers]
        h_raw = paths.cfr(frequencies=self.frequencies,
                          sampling_frequency=1.0,
                          num_time_steps=1,
                          normalize_delays=True,
                          normalize=False,
                          out_type="numpy")

        lnk_delay_arr = []
        lnk_loss_arr = []
        h_normalized_arr = []

        for rx_id, curr_rx_node in enumerate(rx_nodes):
            h = extract_link_cfr(h_raw, rx_id)
            tx_pos = self.node_info[tx_node].pos
            rx_pos = self.node_info[curr_rx_node].pos
            lnk_delay, lnk_loss, h_normalized = self._compose_link_channel(
                tau[rx_id], h, tx_node, tx_pos, curr_rx_node, rx_pos)

            if self.CHECKS_ENABLED:
                power_normalized = np.mean(np.abs(h_normalized) ** 2)
                assert math.isclose(power_normalized, 1.0, rel_tol=1e-3)   # Should be close to 1

            if self.VERBOSE:
                print(f'{self.sim_time/1e9}s: lnk_delay = {lnk_delay}ns, wb_loss = {lnk_loss:.3f}dB, CFR shape: {h_normalized.shape}')

            lnk_delay_arr.append(lnk_delay)
            lnk_loss_arr.append(lnk_loss)
            h_normalized_arr.append(h_normalized)

        return rx_nodes, lnk_delay_arr, lnk_loss_arr, h_normalized_arr


    def _get_mobility_history(self, node_id):
        ts = sorted(self.node_info[node_id].pos_history.keys())
        pos = [self.node_info[node_id].pos_history[t].copy() for t in ts]
        return ts, pos


    def _init_mobility(self, sim_init_msg):
        # Store information about each node: ID, mobility model
        self.node_orientations = {}
        for node_info in sim_init_msg.nodes:
            self.node_orientations[node_info.id] = resolve_node_orientation(node_info)
            if (node_info.HasField("constant_position_model")):
                # fixed position; no mobility
                pos = node_info.constant_position_model.position
                self.node_info[node_info.id] = ConstantMobility(node_info.id, [pos.x, pos.y, pos.z],
                    history_limit=self.mobility_history_limit)
            elif (node_info.HasField("random_walk_model")):
                # mobile scenario
                random_walk_model = node_info.random_walk_model
                pos = random_walk_model.position

                mode = None
                if random_walk_model.HasField("wall_value"):
                    mode = RandomWalkMobility.MODE_WALL
                    mode_params = random_walk_model.wall_value
                elif random_walk_model.HasField("time_value"):
                    mode = RandomWalkMobility.MODE_TIME
                    mode_params = random_walk_model.time_value
                elif random_walk_model.HasField("distance_value"):
                    mode = RandomWalkMobility.MODE_DISTANCE
                    mode_params = random_walk_model.distance_value

                speed = None
                if random_walk_model.speed.HasField("uniform"):
                    speed = RandomWalkMobility.SPEED_UNIFORM
                    speed_params = (random_walk_model.speed.uniform.min, random_walk_model.speed.uniform.max)
                elif random_walk_model.speed.HasField("constant"):
                    speed = RandomWalkMobility.SPEED_CONSTANT
                    speed_params = (random_walk_model.speed.constant.value,)
                elif random_walk_model.speed.HasField("normal"):
                    speed = RandomWalkMobility.SPEED_NORMAL
                    speed_params = (random_walk_model.speed.normal.mean, random_walk_model.speed.normal.variance)

                direction = None
                if random_walk_model.direction.HasField("uniform"):
                    direction = RandomWalkMobility.DIRECTION_UNIFORM
                    direction_params = (random_walk_model.direction.uniform.min,
                                        random_walk_model.direction.uniform.max)
                elif random_walk_model.direction.HasField("constant"):
                    direction = RandomWalkMobility.DIRECTION_CONSTANT
                    direction_params = (random_walk_model.direction.constant.value,)
                elif random_walk_model.direction.HasField("normal"):
                    direction = RandomWalkMobility.DIRECTION_NORMAL
                    direction_params = (random_walk_model.direction.normal.mean,
                                        random_walk_model.direction.normal.variance)

                rng = self._make_mobility_rng(node_info.id) if (self.absolute_time_mobility or
                    self.randomness["mapping_version"] == 1) else None
                self.node_info[node_info.id] = RandomWalkMobility(node_info.id, [pos.x, pos.y, pos.z],
                                                                  mode, mode_params, speed, speed_params,
                                                                  direction, direction_params, rng=rng,
                                                                  history_limit=self.mobility_history_limit)


            elif (node_info.HasField("waypoint_model")):
                # Radio node with a predefined polyline path (Option C): the
                # server simulates the motion analytically and deterministically
                # (constant speed + waypoint pauses), the same WaypointMobility
                # used by passive objects. The first waypoint is the start
                # position; after the last waypoint the node stays put.
                waypoint_model = node_info.waypoint_model
                mobility_waypoints = [((w.position.x, w.position.y, w.position.z), w.pause_s)
                                      for w in waypoint_model.waypoints]
                try:
                    mobility = WaypointMobility(node_info.id, mobility_waypoints,
                                                waypoint_model.speed,
                                                history_limit=self.mobility_history_limit)
                except ValueError as error:
                    raise ValueError(f"Node {node_info.id}: {error}") from error
                self.node_info[node_info.id] = mobility


    def _resolve_passive_material(self, name):
        '''
        Resolve a passive object's radio material by name. One instance per
        name is reused across objects (Scene.add skips identical names).
        '''
        name = (name or "").strip() or HUMAN_BODY_MATERIAL_NAME
        if name in self._passive_materials:
            return self._passive_materials[name]
        if name == HUMAN_BODY_MATERIAL_NAME:
            material = RadioMaterial(name=name, **HUMAN_BODY_MATERIAL_PARAMS)
        elif name in ITU_MATERIALS_PROPERTIES:
            material = ITURadioMaterial(name=name, itu_type=name)
        else:
            raise ValueError(f"Unsupported passive object material '{name}'; "
                             f"use '{HUMAN_BODY_MATERIAL_NAME}' or an ITU material type")
        self._passive_materials[name] = material
        return material


    @staticmethod
    def _passive_orientation_rad(passive_msg):
        '''Explicit passive-object orientation (degrees) -> Sionna Euler [rad].

        Same convention and range validation as resolve_node_orientation();
        returns None when no orientation is set (heading-following or the
        mesh's exported orientation apply).
        '''
        if not passive_msg.HasField("orientation"):
            return None
        orientation = passive_msg.orientation
        angles_degrees = np.asarray([orientation.azimuth, orientation.elevation, orientation.roll],
                                    dtype=float)
        if not np.all(np.isfinite(angles_degrees)):
            raise ValueError(f"Passive object {passive_msg.id} orientation must be finite")
        if not (-180.0 <= angles_degrees[0] <= 180.0
                and -90.0 <= angles_degrees[1] <= 90.0
                and -180.0 <= angles_degrees[2] <= 180.0):
            raise ValueError(f"Passive object {passive_msg.id} orientation is outside the supported degree range")
        return np.deg2rad(angles_degrees).tolist()


    def _load_passive_animation(self, manifest_path, object_id):
        '''
        Load a walk-animation manifest and all of its pose frames.

        The manifest (JSON) describes a seamless loop of single-mesh pose
        frames that share one topology; frame paths come from
        ``files.frames_dir`` with the "####" frame-index token and are
        resolved relative to the manifest's directory. Every frame is baked
        with the +90-degree z-rotation of PASSIVE_ANIMATION_FORWARD_ROTATION
        (exported forward axis -Y becomes +X) and all frames are normalized by
        one constant AABB-center offset, so the gait's bobbing/sway is
        preserved while the object's AABB center can follow the waypoints.

        :returns: dict with "frames" (N, V, 3) float64, "stride_m",
                  "first_frame" (path of the first pose frame) and
                  "n_frames"
        '''
        if not os.path.isfile(manifest_path):
            raise ValueError(f"Passive object {object_id}: animation manifest not found: {manifest_path}")
        try:
            with open(manifest_path) as handle:
                manifest = json.load(handle)
        except (json.JSONDecodeError, UnicodeDecodeError) as error:
            raise ValueError(f"Passive object {object_id}: animation manifest is not valid JSON: {manifest_path}") from error

        required_keys = ("frames", "frame_start", "frame_end", "stride_per_loop_m", "files")
        missing = [key for key in required_keys if key not in manifest]
        if missing:
            raise ValueError(f"Passive object {object_id}: animation manifest {manifest_path} lacks required keys: "
                             f"{', '.join(missing)}")
        frames_dir = manifest["files"].get("frames_dir", "")
        if PASSIVE_ANIMATION_FRAME_TOKEN not in frames_dir:
            raise ValueError(f"Passive object {object_id}: animation manifest files.frames_dir must contain the "
                             f"'{PASSIVE_ANIMATION_FRAME_TOKEN}' frame token, got '{frames_dir}'")
        digits = frames_dir.count(PASSIVE_ANIMATION_FRAME_TOKEN[-1])
        frame_start = int(manifest["frame_start"])
        frame_end = int(manifest["frame_end"])
        if frame_end < frame_start:
            raise ValueError(f"Passive object {object_id}: animation frame_end ({frame_end}) is before "
                             f"frame_start ({frame_start})")
        stride = float(manifest["stride_per_loop_m"])
        if not np.isfinite(stride) or stride <= 0.0:
            raise ValueError(f"Passive object {object_id}: animation stride_per_loop_m must be finite and > 0, got {stride}")

        manifest_dir = os.path.dirname(os.path.abspath(manifest_path))
        frame_paths = []
        for index in range(frame_start, frame_end + 1):
            name = frames_dir.replace(PASSIVE_ANIMATION_FRAME_TOKEN, f"{index:0{digits}d}")
            path = name if os.path.isabs(name) else os.path.join(manifest_dir, name)
            if not os.path.isfile(path):
                raise ValueError(f"Passive object {object_id}: animation frame not found: {path}")
            frame_paths.append(path)

        # Load all frames (read-only; no scene access) and verify the shared
        # topology that linear vertex morphing requires.
        frames = []
        reference_faces = None
        n_vertices = None
        expected_vertices = manifest.get("verts_per_frame")
        for path in frame_paths:
            mesh = load_mesh(path)
            mesh_params = mi.traverse(mesh)
            vertices = np.asarray(dr.unravel(mi.Point3f, mesh_params["vertex_positions"]),
                                  dtype=np.float64).reshape(3, -1).T
            faces = np.asarray(mesh_params["faces"])
            if reference_faces is None:
                reference_faces = faces
                n_vertices = vertices.shape[0]
                if expected_vertices is not None and n_vertices != int(expected_vertices):
                    raise ValueError(f"Passive object {object_id}: animation frame {path} has {n_vertices} vertices, "
                                     f"manifest declares {expected_vertices}")
            elif vertices.shape != (n_vertices, 3) or not np.array_equal(faces, reference_faces):
                raise ValueError(f"Passive object {object_id}: animation frame topology differs from the first frame: {path}")
            frames.append(vertices)

        frames = np.stack(frames)  # (N, V, 3)
        # Bake the forward-axis rotation into every frame ...
        frames = frames @ PASSIVE_ANIMATION_FORWARD_ROTATION.T
        # ... and normalize by one constant AABB-center offset (the mean over
        # frames), preserving the per-frame bobbing/sway.
        centers = 0.5 * (frames.min(axis=1) + frames.max(axis=1))  # (N, 3)
        frames = frames - centers.mean(axis=0)
        return {
            "frames": frames,
            "stride_m": stride,
            "first_frame": frame_paths[0],
            "n_frames": len(frame_paths),
        }


    def _init_passive_objects(self, sim_init_msg, scene_dir):
        '''
        Load passive scatterer meshes into the scene and initialize their
        server-side waypoint mobility (Option A: ns-3 sends the model
        parameters once at Start(); positions are updated per CSI request).

        Waypoint positions refer to the mesh's axis-aligned bounding-box
        center. The ground-truth CSV (time, ID, position, velocity) is
        written to NS3SIONNA_PASSIVE_GT_CSV (default: passive_ground_truth.csv
        in the server's working directory), one row per object per request.
        '''
        self.passive_objects = {}
        self._passive_materials = {}
        if self._passive_gt_file is not None:
            self._passive_gt_file.close()
            self._passive_gt_file = None

        passive_msgs = list(sim_init_msg.passive_objects)
        if not passive_msgs:
            return

        if self.mode == SionnaEnv.MODE_P2MP_LAH:
            raise ValueError("MODE_P2MP_LAH is not supported with passive objects")
        if sim_init_msg.fixed_coherence_time_ms <= 0:
            raise ValueError("fixed_coherence_time_ms must be > 0 when passive objects are configured")

        node_ids = set(self.node_info.keys())
        seen_ids = set()
        attached_node_ids = set()  # a radio node may be attached to at most one passive object
        prepared = []
        # Pass 1: validate everything without touching the scene, so a bad
        # configuration never leaves partially added passive objects behind.
        for passive_msg in passive_msgs:
            if passive_msg.id < PASSIVE_OBJECT_ID_MIN:
                raise ValueError(f"Passive object id {passive_msg.id} must be >= {PASSIVE_OBJECT_ID_MIN}")
            if passive_msg.id in node_ids or passive_msg.id in seen_ids:
                raise ValueError(f"Passive object id {passive_msg.id} collides with a radio node or another passive object")
            # Static mesh XOR walk animation.
            has_animation = passive_msg.HasField("animation")
            if has_animation and passive_msg.mesh_file:
                raise ValueError(f"Passive object {passive_msg.id}: mesh_file must be empty when animation is set")
            if not has_animation and not passive_msg.mesh_file:
                raise ValueError(f"Passive object {passive_msg.id} requires a mesh_file or an animation")
            if has_animation and passive_msg.HasField("orientation"):
                raise ValueError(f"Passive object {passive_msg.id}: explicit orientation is not supported for "
                                 f"animated meshes (use align_to_heading)")
            animation = None
            if has_animation:
                manifest_path = passive_msg.animation.manifest_file
                if not os.path.isabs(manifest_path):
                    manifest_path = os.path.join(scene_dir, manifest_path)
                # Read-only frame loading; fails before any scene mutation.
                animation = self._load_passive_animation(manifest_path, passive_msg.id)
                mesh_path = animation["first_frame"]
            else:
                mesh_path = os.path.join(scene_dir, passive_msg.mesh_file)
                if not os.path.isfile(mesh_path):
                    raise ValueError(f"Passive object mesh not found: {mesh_path}")

            mobility_waypoints = [((w.position.x, w.position.y, w.position.z), w.pause_s)
                                  for w in passive_msg.mobility.waypoints]
            try:
                mobility = WaypointMobility(passive_msg.id, mobility_waypoints,
                                            passive_msg.mobility.speed,
                                            history_limit=self.mobility_history_limit)
            except ValueError as error:
                raise ValueError(f"Passive object {passive_msg.id}: {error}") from error

            material = self._resolve_passive_material(passive_msg.material)
            orientation = self._passive_orientation_rad(passive_msg)

            # Resolve and validate the radio nodes attached to this object.
            # An attachment co-moves its node with the parent: before every
            # CSI request the server places the node at parent_pos +
            # R_z(heading)*offset (see _place_attached_nodes), overriding the
            # node's own mobility.
            attachments = []
            for attachment_msg in passive_msg.attachments:
                attached_id = attachment_msg.node_id
                if attached_id not in node_ids:
                    raise ValueError(f"Passive object {passive_msg.id}: attachment references unknown "
                                     f"radio node {attached_id}")
                if attached_id in attached_node_ids:
                    raise ValueError(f"Passive object {passive_msg.id}: radio node {attached_id} is "
                                     f"attached to more than one passive object")
                offset = np.array([attachment_msg.offset.x, attachment_msg.offset.y,
                                   attachment_msg.offset.z], dtype=float)
                if not np.all(np.isfinite(offset)):
                    raise ValueError(f"Passive object {passive_msg.id}: attachment offset must be finite")
                attached_node_ids.add(attached_id)
                attachments.append({"node_id": attached_id,
                                    "offset": offset,
                                    "follow_heading": bool(attachment_msg.follow_heading)})

            seen_ids.add(passive_msg.id)
            prepared.append((passive_msg, mesh_path, mobility, material, orientation,
                             mobility_waypoints, animation, attachments))

        # Pass 2: load the meshes and add the scene objects.
        for (passive_msg, mesh_path, mobility, material, orientation, mobility_waypoints,
             animation, attachments) in prepared:
            mesh = load_mesh(mesh_path)
            obj = SceneObject(mi_mesh=mesh, name=f"passive-{passive_msg.id}",
                              radio_material=material,
                              position=mi.Point3f(float(mobility.pos[0]),
                                                  float(mobility.pos[1]),
                                                  float(mobility.pos[2])))
            self.scene.add(obj)
            self.passive_objects[passive_msg.id] = {
                "mobility": mobility,
                "object": obj,
                "explicit_orientation": orientation,
                "align_to_heading": passive_msg.align_to_heading,
                "animation": animation,
                "attachments": attachments,
                # Travel heading retained while the parent is stationary; the
                # attached nodes' offsets rotate with it (body-mounted).
                "last_heading": None,
            }
            if attachments:
                attached_ids = ", ".join(str(a["node_id"]) for a in attachments)
                print(f"[passive] object {passive_msg.id}: attaches radio node(s) {attached_ids}", flush=True)
            if animation is not None:
                print(f"[passive] object {passive_msg.id}: animated walk mesh={mesh_path} "
                      f"({animation['n_frames']} frames, stride={animation['stride_m']} m), "
                      f"material={passive_msg.material or HUMAN_BODY_MATERIAL_NAME}, "
                      f"waypoints={len(mobility_waypoints)}, speed={passive_msg.mobility.speed} m/s, "
                      f"align_to_heading={passive_msg.align_to_heading}", flush=True)
            else:
                print(f"[passive] object {passive_msg.id}: mesh={mesh_path}, "
                      f"material={passive_msg.material or HUMAN_BODY_MATERIAL_NAME}, "
                      f"waypoints={len(mobility_waypoints)}, speed={passive_msg.mobility.speed} m/s, "
                      f"align_to_heading={passive_msg.align_to_heading}", flush=True)

        gt_path = os.environ.get("NS3SIONNA_PASSIVE_GT_CSV", "passive_ground_truth.csv")
        resume = getattr(self, "resume_passive_ground_truth", False)
        # Lock before truncating so another session cannot clobber this trace.
        gt_file = open(gt_path, "r+" if resume else "a+", buffering=1, encoding="ascii")
        try:
            fcntl.flock(gt_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
            if not resume:
                gt_file.seek(0)
                gt_file.truncate()
                gt_file.write("time_ns,id,x,y,z,vx,vy,vz\n")
        except OSError as error:
            gt_file.close()
            raise ValueError(f"Cannot open passive ground truth for this session: {gt_path}") from error
        self._passive_gt_file = gt_file

    def passive_object_checkpoint(self):
        """Keep dynamic poses and the acknowledged GT length, without serializing meshes."""
        self._passive_gt_file.flush()
        self._passive_gt_file.seek(0, os.SEEK_END)
        return (self._passive_gt_file.tell(),
                {key: (entry["mobility"], entry["last_heading"])
                 for key, entry in self.passive_objects.items()})

    def restore_passive_object_checkpoint(self, state):
        """Restore the committed poses and discard GT from the interrupted request."""
        offset, objects = state
        if objects.keys() != self.passive_objects.keys():
            raise ValueError("Passive object checkpoint does not match the scene")
        self._passive_gt_file.seek(0, os.SEEK_END)
        if self._passive_gt_file.tell() < offset:
            raise ValueError("Passive ground-truth file is shorter than its checkpoint")
        self._passive_gt_file.seek(offset)
        self._passive_gt_file.truncate()
        for key, (mobility, heading) in objects.items():
            entry = self.passive_objects[key]
            entry["mobility"] = mobility
            entry["last_heading"] = heading

    def _place_passive_objects(self, req_sim_time):
        '''
        Advance all passive objects to req_sim_time [ns], update their scene
        transforms (position/velocity/orientation, or absolute walk-pose
        vertices for animated meshes) and append the ground-truth row.
        Called before the PathSolver run of every CSI request.
        '''
        if not self.passive_objects:
            return

        animated_vertices = []
        for passive_id, entry in self.passive_objects.items():
            mobility = entry["mobility"]
            mobility.update_to_time(req_sim_time)
            pos = mobility.pos
            velo = mobility.velocity

            obj = entry["object"]
            animation = entry.get("animation")
            if np.linalg.norm(velo) > self.MOBILITY_EPS:
                entry["last_heading"] = math.atan2(float(velo[1]), float(velo[0]))
            heading = entry["last_heading"]
            if animation is None:
                obj.position = mi.Point3f(float(pos[0]), float(pos[1]), float(pos[2]))
            else:
                # Animated walk: the gait phase follows the distance traveled
                # along the waypoints (feet do not slip; frozen during pauses).
                # Adjacent pose frames are interpolated (shared topology) and
                # written as ABSOLUTE world vertices through the same
                # mi_scene_params path that Sionna's position/orientation
                # setters use -- no mesh reload, no double-applied root motion
                # (the exported frames are in-place "treadmill" poses).
                distance = mobility.get_distance_traveled(req_sim_time)
                vertices = animation_interpolated_vertices(animation["frames"],
                                                           animation["stride_m"],
                                                           distance)
                if entry["align_to_heading"] and heading is not None:
                    # Heading about z aligns the mesh forward axis (+x after
                    # the baked load-time rotation) with the travel direction.
                    cosine = math.cos(heading)
                    sine = math.sin(heading)
                    rotated = np.empty_like(vertices)
                    rotated[:, 0] = cosine * vertices[:, 0] - sine * vertices[:, 1]
                    rotated[:, 1] = sine * vertices[:, 0] + cosine * vertices[:, 1]
                    rotated[:, 2] = vertices[:, 2]
                    vertices = rotated
                # The frames are normalized by a constant AABB-center offset,
                # so translating by the waypoint position keeps the mesh's
                # AABB center on the path while preserving bobbing/sway.
                vertices = vertices + pos
                animated_vertices.append((obj.mi_mesh.id() + ".vertex_positions",
                                          dr.ravel(mi.Point3f(
                                              np.ascontiguousarray(vertices.T, dtype=np.float32)))))

            obj.velocity = mi.Vector3f(float(velo[0]), float(velo[1]), float(velo[2]))

            if animation is None:
                if entry["explicit_orientation"] is not None:
                    obj.orientation = mi.Point3f(*entry["explicit_orientation"])
                elif entry["align_to_heading"] and heading is not None:
                    # Sionna Euler angles (alpha, beta, gamma) rotate about
                    # (z, y, x); with the mesh forward axis = +x, the heading
                    # about z aligns the mesh with the travel direction.
                    obj.orientation = mi.Point3f(heading, 0.0, 0.0)

            if self._passive_gt_file is not None:
                self._passive_gt_file.write(
                    f"{req_sim_time},{passive_id},"
                    f"{pos[0]:.6f},{pos[1]:.6f},{pos[2]:.6f},"
                    f"{velo[0]:.6f},{velo[1]:.6f},{velo[2]:.6f}\n")

        if animated_vertices:
            # Commit the poses together so the scene acceleration structure is
            # updated once for the crowd rather than once per animated person.
            params = self.scene.mi_scene_params
            for key, vertices in animated_vertices:
                params[key] = vertices
            params.update()
            self.scene.scene_geometry_updated()


    def _place_attached_nodes(self, req_sim_time):
        '''
        Place every radio node attached to a passive object at
            parent_pos + R_z(heading) * offset
        for req_sim_time [ns], overriding the node's own mobility. Called
        right after _place_passive_objects, so the parent's waypoint mobility
        is already advanced to req_sim_time.

        The heading is the parent's travel direction (atan2 of its velocity)
        while it moves; while the parent is stationary (waypoint pause or after
        the final arrival) the last travel heading is retained. A body-mounted
        attachment (follow_heading) rotates its offset with the heading
        (offset frame: forward = +x, left = +y, up = +z); a fixed attachment
        keeps a constant world offset. The attached node's velocity is set to
        the parent's translational velocity (rotational Doppler at waypoint
        corners is not modeled).
        '''
        if not self.passive_objects:
            return

        for passive_id, entry in self.passive_objects.items():
            attachments = entry.get("attachments")
            if not attachments:
                continue

            mobility = entry["mobility"]
            parent_pos = mobility.pos
            parent_velo = mobility.velocity
            speed = float(np.linalg.norm(parent_velo))

            # Travel heading while moving; retain the last one when stationary.
            if speed > self.MOBILITY_EPS:
                heading = math.atan2(float(parent_velo[1]), float(parent_velo[0]))
                entry["last_heading"] = heading
            else:
                heading = entry.get("last_heading")
                if heading is None:
                    heading = 0.0

            cosine = math.cos(heading)
            sine = math.sin(heading)
            for attachment in attachments:
                node_id = attachment["node_id"]
                offset = attachment["offset"]
                if attachment["follow_heading"]:
                    # Rotate the body-mounted offset with the travel heading.
                    world_offset = np.array([cosine * offset[0] - sine * offset[1],
                                             sine * offset[0] + cosine * offset[1],
                                             offset[2]])
                else:
                    world_offset = offset
                node = self.node_info[node_id]
                # update_pos requires a non-decreasing time; the node was
                # already advanced (or has constant-position mobility), so
                # req_sim_time >= its last_update holds.
                node_pos = parent_pos + world_offset
                node.update_pos(int(req_sim_time), node_pos, parent_velo, False)
                # Ground-truth row for the attached node, keyed by its radio
                # node id (< PASSIVE_OBJECT_ID_MIN, vs. >= for passive meshes).
                # The server also feeds the co-moving position back into the
                # ns-3 mobility model with each CSI response, but that feedback
                # is position-only (no velocity) and tied to channel
                # computations; this row is the authoritative co-moving
                # trajectory (position AND velocity, written per CSI request)
                # for offline analysis (e.g. a smartphone held by a walking
                # person), so nothing needs re-deriving offline.
                if self._passive_gt_file is not None:
                    self._passive_gt_file.write(
                        f"{req_sim_time},{node_id},"
                        f"{node_pos[0]:.6f},{node_pos[1]:.6f},{node_pos[2]:.6f},"
                        f"{parent_velo[0]:.6f},{parent_velo[1]:.6f},{parent_velo[2]:.6f}\n")


    def run(self, bind="tcp://*:5555"):
        '''
        Handles communication with the ns3 simulator using ZMQ socket
        '''

        context = zmq.Context()
        socket = zmq.Socket(context, zmq.REP)
        socket.bind(bind)

        print(f"Sionna server socket ready at {socket.getsockopt_string(zmq.LAST_ENDPOINT)}")

        last_call_times = deque(maxlen=10)
        total_num_csi_samples = 0

        do_terminate = False
        while not do_terminate:
            # Receive message from ns3 simulator
            ns3_msg_str = socket.recv()

            # Deserialize received message
            ns3_msg = message_pb2.Wrapper()
            ns3_msg.ParseFromString(ns3_msg_str)

            # Prepare reply message
            resp_msg = message_pb2.Wrapper()

            # Fill the reply message
            if ns3_msg.HasField("sim_init_msg"):
                # handle SimInitMessage & send ACK
                try:
                    successful, error_msg = self.init_simulation_env(ns3_msg.sim_init_msg)
                except ValueError as error:
                    successful, error_msg = False, str(error)
                resp_msg.sim_ack.no_error = successful
                resp_msg.sim_ack.error_msg = error_msg
                if successful and ns3_msg.sim_init_msg.HasField("passive_irs"):
                    resp_msg.sim_ack.passive_irs_configured = True
                    resp_msg.sim_ack.passive_irs_paths_configured = (
                        ns3_msg.sim_init_msg.passive_irs.HasField("path_mask"))
                if successful and ns3_msg.sim_init_msg.passive_objects:
                    resp_msg.sim_ack.passive_objects_configured = True
                resp_msg.sim_ack.SetInParent()

                if successful:
                    print("Sionna server init sucessful ...")
                else:
                    print("Sionna server init failed ...")
                    do_terminate = True

            elif ns3_msg.HasField("channel_state_request"):
                # handle ChannelStateRequest by sending ChannelStateResponse
                start_time = time.time()
                try:
                    num_csi_req = self.compute_cfr(ns3_msg.channel_state_request, resp_msg)
                    self.resource_limits.check(resp_msg.ByteSize(), "reply_bytes")
                except ValueError as error:
                    resp_msg.Clear()
                    resp_msg.sim_ack.no_error = False
                    resp_msg.sim_ack.error_msg = str(error)
                    num_csi_req = 0
                total_num_csi_samples += num_csi_req
                last_call_times.append(time.time() - start_time)

                if total_num_csi_samples % 1000 == 0: # every 1k make printout
                    print(f'Total no. computed CSI samples: {millify(total_num_csi_samples)}')

                if self.VERBOSE:
                    avg_call_time = sum(last_call_times) / len(last_call_times)
                    print("t=%.9fs: average event processing time: %.2f sec"
                          % (ns3_msg.channel_state_request.time/1e9, avg_call_time))
                    # show GPU load
                    if self.uses_gpu:
                        GPUtil.showUtilization()

            elif ns3_msg.HasField("irs_profile_update"):
                self.update_irs_profile(ns3_msg.irs_profile_update, resp_msg)

            elif ns3_msg.HasField("sim_close_request"):
                do_terminate = True
                resp_msg.sim_ack.SetInParent()

            # Serialize and send the reply message
            socket.send(resp_msg.SerializeToString())

        socket.close()
        if self._passive_gt_file is not None:
            self._passive_gt_file.close()
            self._passive_gt_file = None
        print("Computed no. CSI samples: %d" % total_num_csi_samples)
        print("Sionna server socket closed.")


    def release(self):
        if self._passive_gt_file is not None:
            self._passive_gt_file.close()
            self._passive_gt_file = None
        # delete / release the scene before loading a new one
        del self.scene
        gc.collect()  # force garbage collection


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument("--bind", default="tcp://*:5555", help="ZeroMQ server bind endpoint")
    parser.add_argument("--model_folder", type=str, default='models/', help="The folder containing the XML files of the scenes")
    parser.add_argument("--single_run", help="Whether not to terminate after single run", action='store_true')
    parser.add_argument("--default_mode", type=int, default=SionnaEnv.MODE_P2MP, help="Which mode to use if not set by ns3")
    parser.add_argument("--rt_fast", help="Use simplified raytracing for faster computations (same as --rt_mode=1)", action='store_true')
    parser.add_argument("--rt_mode", type=int, choices=[1, 2, 3], default=None,
                        help="RT parameter bundle: 1=fast, 2=normal (default), 3=ultra; "
                             "takes precedence over --rt_fast. Switchable at runtime via "
                             "the dashboard (POST /api/rt_mode) or env.set_rt_mode()")
    parser.add_argument("--rt_max_parallel_links", type=int, default=256, help="Max no. of link simulated at once; depends on GPU memory")
    parser.add_argument("--est_csi", help="Whether to estimate complex CSI per OFDM subcarrier", type=bool, default=True)
    parser.add_argument("--verbose", help="Whether to run in verbose mode", action='store_true')
    parser.add_argument("--equidistant_walk_steps", type=int, default=0,
                        help="Fixed internal mobility step in ns; 0 uses request intervals")
    parser.add_argument("--mobility_history_limit", type=int, default=1024,
                        help="Maximum retained history records per node; 0 disables history")
    parser.add_argument("--mobility_bbox_toggle", action='store_true',
                        help="Reflect mobile nodes at the scene x/y bounding box")
    parser.add_argument("--mobility_bbox_margin", type=float, default=1.0,
                        help="Outward scene bounding-box margin in meters")
    for name, value in vars(ResourceLimits()).items():
        parser.add_argument("--" + name, type=int, default=value,
                            help="Positive inclusive channel resource limit")
    args = parser.parse_args()

    print("ns3sionna 2.0")
    while True:
        print("Using config: model_folder=%s, single_run=%s, mode=%d, rt_fast=%s, rt_max_parallel_links=%d, est_csi=%r"
              % (args.model_folder, args.single_run, args.default_mode, args.rt_fast, args.rt_max_parallel_links, args.est_csi))
        print("Waiting for new job ...")
        env = SionnaEnv(args.model_folder, args.rt_fast, args.default_mode, args.rt_max_parallel_links,
                        args.est_csi, VERBOSE=args.verbose,
                        equidistant_walk_steps=args.equidistant_walk_steps,
                        mobility_bbox_margin=args.mobility_bbox_margin,
                        mobility_bbox_enabled=args.mobility_bbox_toggle,
                        mobility_history_limit=args.mobility_history_limit,
                        rt_mode=args.rt_mode,
                        resource_limits=ResourceLimits(**{
                            name: getattr(args, name) for name in vars(ResourceLimits())}))
        env.run(args.bind)

        if args.single_run:
            break
