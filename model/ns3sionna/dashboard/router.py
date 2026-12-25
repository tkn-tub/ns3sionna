"""Bridge from the ns3sionna ROUTER session lifecycle to the ns3sionna dashboard.

``ns3sionna_router.py`` (ns3sionna 2.0, ``model/ns3sionna``) calls these hooks:

    RouterDashboard(zmq_bind, model_folder=..., rt_mode_control=..., rt_fast=...)
    .prepare(env)                       -> collector; attaches env._dashboard
    .opened(number, init_msg, env, collector)
    .closed(number)
    .start(http_port) / .stop()
    env._dashboard.note_cfr(request_msg, reply_msg, latency_s)   # per CFR

Unlike :func:`dashboard.attach.start_dashboard` (used with the standalone
patched ``ns3sionna_server.py``), this adapter never reads the server's
SionnaEnv: with ``--isolated-worker`` the env lives inside a worker process.
Every metric is derived from the ZeroMQ protobuf messages that flow through
the ROUTER (``SimInitMessage``, ``ChannelStateRequest``/``ChannelStateResponse``
from ``model/message.proto``): node trails and positions, per-link wideband
loss and the MI-based effective-SNR series are reconstructed router-side from
the wire format.

Wire-format notes (``mimo_data_contract.append_cfr_to_message``):

* ``rx_nodes[].csi_real/csi_imag`` flatten the ``[n_rx, n_tx, n_sc]`` CFR in
  ``[sc, rx, tx]`` C order (tx fastest); ``num_rx_antennas``/``num_tx_antennas``
  default to 1 when absent (proto3 zero).
* The wire CFR is NORMALIZED (``h / sqrt(mean|h|^2)``); the raw scale is
  restored with the per-link ``wb_loss`` field (dB) so that
  ``snr_metric.su_mimo_effective_snr_db`` recomputes the same wideband loss
  the server reported (``wb_loss_db = -10*log10(mean|h|^2)``).

Fail-soft contract: hooks never raise. Any
failure is logged and reported so the ROUTER keeps serving simulations.

Integration note: the session handle deliberately does NOT expose a
``.collector`` attribute. A patched ``ns3sionna_server`` looks for
``self._dashboard.collector`` inside its CFR hot path; without that
attribute its hooks degrade to a non-fatal log line and the ROUTER hook below
stays the single feed (no double counting).
"""
from __future__ import annotations

import json
import logging
import math
import sys
import threading
import time
from collections import OrderedDict
from typing import Callable, Optional

from .collector import MetricsCollector
from .cpu import start_cpu_poller
from .gpu import start_gpu_poller
from .http_server import DashboardHttpServer
from .walls import WallCache

# Trail history per node (sim_time_ns -> position). Bounded like the collector's
# TRAIL_MAX_POINTS downsampling keeps the payload small.
TRAIL_HISTORY_MAX = 2000


class ConstantMobility:
    """View-side stand-in for the server's ConstantMobility model.

    The class NAME drives the collector's AP/STA heuristics (the sole
    ConstantMobility node is the AP; uplink CFRs are dropped), so this mirrors
    ``sionna.ns3sionna.mobility.ConstantMobility`` without importing Sionna.
    """

    def __init__(self, pos):
        self.pos = [float(x) for x in pos]
        self.velocity = [0.0, 0.0, 0.0]
        self.pos_history = {}

    def history_statistics(self):
        return {"entries": len(self.pos_history), "bytes": None}


class RandomWalkMobility(ConstantMobility):
    """View-side stand-in for the server's RandomWalkMobility model."""


mobility_classes = {
    "constant_position_model": ConstantMobility,
    "random_walk_model": RandomWalkMobility,
}


# RT/mobility config attributes the isolated worker reports once at startup
# (rt_worker_session dispatch.backend["config"]). They are set in SionnaEnv.__init__
# and carried by the one-shot handshake. The worker mirrors this list;
# RouterDashboard.opened surfaces each reported value on the view, and the
# collector reads them back (getattr/_opt) so the UI shows measured values
# instead of "—". Keep in sync with the worker's report keys.
#
# rt_mode is the INITIAL bundle (1/2/3) chosen at init. The phase-3 worker
# control channel (ReplayWorker.control, "\x02" prefix) switches the ACTIVE
# bundle at runtime; the dashboard setter re-mirrors the acked value onto the
# view (see _rt_mode_setter), so the live display follows the switch. There is
# no separate status poll — the handshake carries the initial value and the
# setter's ack keeps rt_mode current. The other attributes stay init-static.
_REPORTED_RT_MOBILITY_ATTRS = (
    "rt_mode",
    "rt_max_depth", "rt_samples_per_src", "rt_max_parallel_links",
    "rt_max_num_paths_per_src",
    "rt_los", "rt_specular_reflection", "rt_diffuse_reflection",
    "rt_refraction", "rt_diffraction", "rt_edge_diffraction",
    "rt_diffraction_lit_region", "rt_synthetic_array",
    "mobility_bbox_enabled", "mobility_bbox_margin",
    "mobility_history_limit", "equidistant_walk_steps",
)


class _RouterEnvView:
    """Minimal env facade the collector pulls live state from.

    Carries the attributes ``MetricsCollector.snapshot()``/``trajectory()``
    read: mobility state (node_info, mode, sub_mode) plus the RT backend and
    RT/mobility config the isolated worker reports at startup
    (rt_backend, uses_gpu, rt_fast and ``_REPORTED_RT_MOBILITY_ATTRS``). The
    router populates them in :meth:`RouterDashboard.opened`; anything not
    reported stays None so the collector reads None and the UI renders "—"
    (no fabricated defaults). Mutated by the ROUTER thread, read by the HTTP
    thread — the collector wraps its pulls in try/except, so rare torn reads
    degrade to a note instead of failing the dashboard. Exception: ``rt_mode``
    is also re-mirrored by the control setter (HTTP thread) after an acked
    runtime switch, so the live view follows the active bundle (see
    :meth:`RouterDashboard._rt_mode_setter`).
    """

    def __init__(self):
        self.node_info = {}
        self.mode = None
        self.sub_mode = None
        # RT state surfaced for the collector's live pull (which reads ONLY
        # this view, never the real SionnaEnv). rt_backend/uses_gpu come from
        # the isolated worker's startup report; rt_fast from the router CLI.
        # Absent/None -> the pull reports None -> the UI renders "—" (no
        # fabricated CPU/GPU/fast default).
        self.rt_backend = None
        self.uses_gpu = None
        self.rt_fast = None
        # RT/mobility config, surfaced from the worker's startup report (see
        # _REPORTED_RT_MOBILITY_ATTRS). None until reported -> the collector
        # reads None -> the UI renders "—" (no fabricated default). rt_mode is
        # the INITIAL bundle from the handshake; the control setter re-mirrors
        # the acked value here at runtime, the rest stay init-static.
        for _attr in _REPORTED_RT_MOBILITY_ATTRS:
            setattr(self, _attr, None)


class _SessionState:
    """Per-session dashboard state (own collector + view + init + trail).

    Each session owns a dedicated :class:`MetricsCollector` so multi-session
    routers keep per-session metrics isolated (CSI rate, latency, wb_loss
    series, Tc, look-ahead). ``status`` is "active" while the session lives and
    "closed" once the ROUTER released it; closed states are retained (bounded)
    so the UI can still review the final run.
    """

    def __init__(self, number, init, view, env=None, collector=None):
        self.number = number
        self.init = init
        self.view = view
        self.env = env          # in-process SionnaEnv only (rt_mode control)
        self.collector = collector   # per-session MetricsCollector
        self.handle = None
        self.status = "active"
        self.opened_at = time.time()
        self.closed_at = None
        self.last_velocity_time_ns = None


class _SessionHandle:
    """Attached by the ROUTER as ``env._dashboard`` (see module docstring).

    Carries the per-session view + collector created in ``prepare`` until
    ``opened`` finalizes them into a :class:`_SessionState`. Keeping them on
    the handle (which the router drops together with the env on init failure)
    avoids a leaking pending registry.
    """

    def __init__(self, dashboard):
        self._dashboard = dashboard
        self._state = None
        self.view = None        # _RouterEnvView, created in prepare()
        self.collector = None   # per-session MetricsCollector, created in prepare()

    def note_cfr(self, request, reply, latency_s):
        if self._state is not None:
            self._dashboard._note_cfr(self._state, request, reply, latency_s)


def _zmq_bind_port(bind: str) -> int:
    """Port number of a ``tcp://host:port`` ZMQ endpoint (0 when absent)."""
    try:
        return int(bind.rsplit(":", 1)[-1])
    except (ValueError, IndexError):
        return 0


def _cfr_matrix(rx_node_info) -> Optional["object"]:
    """Rebuild the raw ``[n_rx, n_tx, n_sc]`` CFR from the wire protobuf.

    Returns None when the payload is empty or inconsistent. The normalized
    wire values are rescaled by ``wb_loss`` (dB) so ``mean|h|^2`` matches the
    server-side wideband loss (see module docstring).
    """
    import numpy as np

    n_rx = int(rx_node_info.num_rx_antennas) or 1
    n_tx = int(rx_node_info.num_tx_antennas) or 1
    n_sc = len(rx_node_info.frequencies)
    if n_sc <= 0 or len(rx_node_info.csi_real) != n_sc * n_rx * n_tx:
        return None
    flat = np.asarray(rx_node_info.csi_real, dtype=float) \
        + 1j * np.asarray(rx_node_info.csi_imag, dtype=float)
    # Wire order is [sc, rx, tx] C-order flat (inverse of the server's
    # transpose([rx, tx, sc], (2, 0, 1))) -> back to [n_rx, n_tx, n_sc].
    h = flat.reshape(n_sc, n_rx, n_tx).transpose(1, 2, 0)
    wb_loss = float(rx_node_info.wb_loss)
    if math.isfinite(wb_loss):
        h = h * (10.0 ** (-wb_loss / 20.0))
    return h


class _HostMetricsFanout:
    """Fan-out sink so the host-wide GPU/CPU pollers update EVERY session.

    GPU/CPU utilisation is a property of the host, not of a session, so the
    same reading is pushed into every live (active + retained) session
    collector. The pollers (``start_gpu_poller``/``start_cpu_poller``) only
    call ``.set_gpu``/``.set_cpu`` on the object they are given, so this proxy
    is a drop-in for a single collector and keeps gpu.py/cpu.py unchanged.
    """

    def __init__(self, dashboard):
        self._dashboard = dashboard

    def _targets(self):
        return self._dashboard._live_collectors()

    def set_gpu(self, gpu) -> None:
        for col in self._targets():
            try:
                col.set_gpu(gpu)
            except Exception:
                pass

    def set_cpu(self, cpu) -> None:
        for col in self._targets():
            try:
                col.set_cpu(cpu)
            except Exception:
                pass


class RouterDashboard:
    """Session-lifecycle adapter between the ROUTER and the ns3sionna dashboard.

    Multi-session aware: every session gets its own :class:`MetricsCollector`
    (isolated CSI rate / latency / wb_loss / Tc / look-ahead), kept in
    ``_sessions`` while active and in the bounded ``_recent`` ring (last
    ``recent_max`` closed sessions) for post-run review. The HTTP server
    resolves ``?session=N`` against this registry via ``_resolve_session``.
    """

    def __init__(self, zmq_bind: str = "", host: str = "127.0.0.1",
                 model_folder: Optional[str] = None,
                 scenario_yaml: Optional[str] = None,
                 rt_mode_control: bool = False,
                 rt_fast: bool = False,
                 start_pollers: bool = True,
                 recent_max: int = 5):
        # Own lock, NOT the router's: the ROUTER holds its lock for the whole
        # compute_cfr call (seconds on GPU), and HTTP/SSE readers must never
        # block behind it. All state mutations happen on the router thread
        # (prepare/opened/note_cfr/closed); this lock only serializes them
        # against the HTTP thread's short dict reads.
        self._lock = threading.RLock()
        self._zmq_bind = zmq_bind or ""
        self._host = host
        self._model_folder = model_folder
        self._rt_mode_control = rt_mode_control
        # CLI --rt-fast (design rule allows CLI args). Only surfaced for
        # isolated sessions; the worker reports its own backend/GPU.
        self._rt_fast = bool(rt_fast)
        self._scenario_yaml = scenario_yaml
        self._recent_max = int(recent_max)
        self._sessions = {}          # session number -> _SessionState (active)
        self._active: list = []      # session numbers, most recent last
        # Bounded ring of closed sessions (newest last) kept selectable for
        # review; evicts the oldest beyond ``recent_max``.
        self._recent: "OrderedDict[int, _SessionState]" = OrderedDict()
        # Last closed session's state (== newest of _recent), kept for the
        # single-session default view / backward compatibility.
        self._last_state = None
        self._walls = WallCache()
        self._server = None
        self._gpu_thread = None
        self._cpu_thread = None
        self._port = None
        self._pollers_started = bool(start_pollers)
        if start_pollers:
            fanout = _HostMetricsFanout(self)
            self._gpu_thread = start_gpu_poller(fanout)
            self._cpu_thread = start_cpu_poller(fanout)

    # ------------------------------------------------------------ ROUTER hooks

    @property
    def collector(self) -> Optional[MetricsCollector]:
        """Collector of the default session (newest active, else last closed).

        Convenience for the single-session case and existing tests; the
        multi-session UI/HTTP path resolves collectors per session instead.
        """
        state = self._default_state()
        return state.collector if state is not None else None

    def _new_collector(self) -> MetricsCollector:
        # env_provider is bound per session: the handle's view is filled by
        # opened(); before that it is an empty facade (snapshot degrades to
        # "waiting"), after close the view object persists for review.
        return MetricsCollector(env_provider=None,
                                zmq_port=_zmq_bind_port(self._zmq_bind),
                                scenario_yaml=self._scenario_yaml)

    def prepare(self, env):
        """ROUTER: called before ``env.init_simulation_env``; returns collector.

        Creates a fresh per-session collector + env view and parks them on the
        session handle (``env._dashboard``). ``opened`` promotes them into the
        session's :class:`_SessionState`. The collector's env_provider is wired
        to the handle's view so live pulls always hit THIS session's state.
        """
        handle = _SessionHandle(self)
        handle.view = _RouterEnvView()
        handle.collector = self._new_collector()
        handle.collector._env_provider = lambda: handle.view
        try:
            env._dashboard = handle
        except Exception as exc:  # exotic env with __slots__ etc.
            logging.warning("[router-dashboard] cannot attach handle: %s", exc)
        return handle.collector

    def opened(self, number, init, env, collector):
        """ROUTER: session ``number`` initialized with ``init`` (SimInitMessage)."""
        try:
            handle = getattr(env, "_dashboard", None)
            view = getattr(handle, "view", None) if handle is not None else None
            col = getattr(handle, "collector", None) if handle is not None else None
            if view is None:
                view = _RouterEnvView()
            if col is None:
                col = self._new_collector()
                col._env_provider = lambda: view
            with self._lock:
                state = _SessionState(number, init, view, env, collector=col)
                state.view.mode = int(init.mode) if init.mode is not None else None
                state.view.sub_mode = int(init.sub_mode) if init.sub_mode is not None else None
                # Isolated worker reports its RT backend + config once at
                # startup (the worker process owns the real SionnaEnv / Mitsuba
                # variant). Surface it on the view so the collector's live pull
                # (which reads ONLY this view) reports the measured values
                # instead of "—". The CLI --rt-fast is surfaced separately
                # below (only for isolated sessions).
                backend = getattr(env, "backend", None)
                reported_cfg = isinstance(backend, dict) and isinstance(
                    backend.get("config"), dict)
                if isinstance(backend, dict):
                    if backend.get("rt_backend") is not None:
                        state.view.rt_backend = backend["rt_backend"]
                    if backend.get("uses_gpu") is not None:
                        state.view.uses_gpu = backend["uses_gpu"]
                    # RT/mobility config the worker set at init. The one-shot
                    # handshake carries the INITIAL bundle; the phase-3 control
                    # channel switches rt_mode at runtime and the setter
                    # re-mirrors the acked value here (see _rt_mode_setter).
                    # Surface it so the dashboard shows measured values instead
                    # of "—".
                    cfg = backend.get("config")
                    if isinstance(cfg, dict):
                        for attr in _REPORTED_RT_MOBILITY_ATTRS:
                            if cfg.get(attr) is not None:
                                setattr(state.view, attr, cfg[attr])
                # The worker does NOT report rt_fast (it reports the rt_mode it
                # derives from it), so for isolated sessions the CLI --rt-fast
                # is the only honest source and is surfaced here (design rule
                # allows CLI args). In-process the real SionnaEnv carries its
                # own rt_fast and the router must not shadow it -> None. This
                # is decoupled from rt_mode_control: isolated sessions now have
                # runtime control too, but rt_fast stays a CLI-only field.
                if reported_cfg:
                    state.view.rt_fast = bool(self._rt_fast)
                for node in init.nodes:
                    kind = node.WhichOneof("model")
                    cls = mobility_classes.get(kind, ConstantMobility)
                    model = getattr(node, kind, None)
                    pos = (0.0, 0.0, 0.0)
                    if model is not None:
                        p = getattr(model, "position", None)
                        if p is not None:
                            pos = (p.x, p.y, p.z)
                    state.view.node_info[int(node.id)] = cls(pos)
                state.handle = handle
                if state.handle is not None:
                    state.handle._state = state
                # A re-open of a retained number drops the stale closed copy.
                self._recent.pop(number, None)
                self._sessions[number] = state
                self._active.append(number)
            col.note_init(self._init_config(init))
        except Exception as exc:
            print(f"[router-dashboard] opened hook failed (non-fatal): {exc}",
                  file=sys.stderr, flush=True)

    def closed(self, number):
        """ROUTER: session ``number`` closed (any reason)."""
        try:
            with self._lock:
                state = self._sessions.pop(number, None)
                if number in self._active:
                    self._active.remove(number)
                if state is not None:
                    if state.handle is not None:
                        state.handle._state = None
                    state.status = "closed"
                    state.closed_at = time.time()
                    # Retain the final view/scene for post-run review (bounded
                    # ring); the map/walls keep showing it until evicted.
                    self._recent[number] = state
                    while len(self._recent) > self._recent_max:
                        self._recent.popitem(last=False)
                    self._last_state = state
            if state is not None and state.collector is not None:
                state.collector.note_closing()
        except Exception as exc:
            print(f"[router-dashboard] closed hook failed (non-fatal): {exc}",
                  file=sys.stderr, flush=True)

    # ------------------------------------------------------------- HTTP server

    def start(self, http_port: int = 8080):
        """Start collector HTTP/SSE server + (already running) pollers."""
        if self._server is not None:
            return self._port
        try:
            server = DashboardHttpServer(
                None, host=self._host, port=int(http_port),
                walls_provider=self._walls_provider(),
                trajectory_provider=None,
                rt_mode_setter=self._rt_mode_setter(),
                sessions_provider=self._sessions_provider,
                session_resolver=self._resolve_session)
            self._port = server.bound_port
            server.start()
            self._server = server
            print(f"[router-dashboard] listening on http://{self._host}:{self._port} "
                  f"(UI: /, JSON: /api/snapshot, SSE: /events)", flush=True)
        except Exception as exc:
            # Fail-soft like attach.start_dashboard: the ROUTER keeps running.
            print(f"[router-dashboard] DISABLED (non-fatal): {exc}",
                  file=sys.stderr, flush=True)
            self._server = None
            self._port = None
        return self._port

    def stop(self):
        if self._server is not None:
            self._server.shutdown()
            self._server = None

    # ---------------------------------------------------------- protobuf feeds

    def _note_cfr(self, state, request, reply, latency_s):
        """Feed one completed CFR request into the session's collector.

        Never raises. Besides positions/CFR/wb_loss this also derives the
        per-request look-ahead depth and coherence time straight from the wire
        protobuf (works for in-process AND isolated-worker sessions, where the
        server env's own counters are not mirrored router-side):

        * look-ahead depth = number of ``ChannelState`` entries in the reply
          (1 = current state only; >1 = mode-3 LAH predictions). Only replies
          with MORE than one state feed the collector's current/peak tracker:
          a single state is the mode-2 fallback (current state only, e.g. a
          mobile TX node) and would make "current" flicker between 1 and the
          LAH depth on every other request. The per-request
          ``meta.lookahead_states`` still reports the raw count (1) for those.
          Peak is tracked by the collector across requests.
        * Tc = ``end_time - start_time`` of the first state (ns -> ms). The
          server sets ``end_time = start_time + Tc - 1`` (mode 3) or
          ``= start_time + Tc`` (mode 2); the 1 ns difference is negligible at
          ms precision, so the same formula is mode-agnostic.
        """
        try:
            collector = state.collector
            if collector is None:
                return
            states = list(reply.channel_state_response.csi)
            num_links = sum(len(st.rx_nodes) for st in states)
            num_samples = 0
            tx_id = int(request.tx_node)
            sim_time_ns = int(request.time)
            # Look-ahead: len(csi) is the LAH depth (number of time steps; the
            # server emits one ChannelState per look-ahead step). n_rx is the
            # receiver count of the first state. The server's own
            # _lookahead_current_states = depth * n_rx, so report both.
            num_states = len(states)
            n_rx = len(states[0].rx_nodes) if num_states else 0
            tc_ms = None
            csi_dims = None
            for st_idx, st in enumerate(states):
                state_time = int(st.start_time) if st.start_time else sim_time_ns
                # proto3: unset submessage fields read as default instances, so
                # use HasField (node ids may be 0, e.g. the Munich STA).
                has_tx = st.HasField("tx_node")
                # Only the first state is at the requested (current) time; the
                # remaining states are Tc-spaced look-ahead predictions. Record
                # positions from the first state only, so the map marker and
                # trail show where the node IS, not ~LAH*Tc into the future.
                # All states still feed the CFR/wb_loss series below.
                if st_idx == 0:
                    # Tc from the first state's [start_time, end_time] window.
                    # Mode 3 (LAH) sets end_time = start_time + Tc - 1 (the -1
                    # keeps intervals non-overlapping), so +1 ns recovers the
                    # true coherence time; mode 2 sets end_time = start_time + Tc
                    # directly (no adjustment). 1 ns is negligible at ms
                    # precision, but this keeps the readout exact per mode.
                    try:
                        tc_ns = int(st.end_time) - int(st.start_time)
                        if tc_ns > 0 and state.view.mode == 3:
                            tc_ns += 1
                        tc_ms = tc_ns / 1e6 if tc_ns > 0 else None
                    except (TypeError, ValueError, AttributeError):
                        tc_ms = None
                    if has_tx and st.tx_node.HasField("position"):
                        self._record_position(state, int(st.tx_node.id),
                                              st.tx_node.position, state_time)
                    for rx in st.rx_nodes:
                        if rx.HasField("position"):
                            self._record_position(state, int(rx.id),
                                                  rx.position, state_time)
                for rx in st.rx_nodes:
                    rx_id = int(rx.id)
                    num_samples += len(rx.csi_real)
                    h = _cfr_matrix(rx)
                    if h is None:
                        continue
                    if csi_dims is None:
                        # Realized antenna dimensions of the CFR (wire-derived,
                        # design rule): h is [n_rx, n_tx, n_sc]. Captured from
                        # the first valid link so it reflects what the channel
                        # response actually carries (SISO -> 1x1), regardless
                        # of the uplink/downlink role filter in note_link_cfr.
                        n_rx_d, n_tx_d, n_sc_d = h.shape
                        csi_dims = {"n_tx": int(n_tx_d), "n_rx": int(n_rx_d),
                                    "n_sc": int(n_sc_d)}
                    tx_for_link = int(st.tx_node.id) if has_tx else tx_id
                    collector.note_link_cfr(rx_id, h, state_time,
                                            tx_node=tx_for_link)
            meta = {"mode": state.view.mode, "sub_mode": state.view.sub_mode,
                    "links": num_links, "zmq_bind": self._zmq_bind,
                    "tc_ms": tc_ms, "lookahead_states": num_states,
                    "lookahead_n_rx": n_rx}
            collector.note_csi_request(num_links, float(latency_s),
                                       sim_time_ns=sim_time_ns, meta=meta,
                                       num_samples=num_samples,
                                       csi_dims=csi_dims)
            if num_states > 1:
                # Only genuine LAH replies (depth > 1 time steps) feed the
                # look-ahead tracker. A single-state reply is the mode-2
                # fallback (current state only, e.g. mobile TX node): feeding
                # it in would make "current" flicker between 1 and the LAH
                # depth. The collector multiplies depth by n_rx to match the
                # server's state accounting.
                collector.note_lookahead_states(num_states, n_rx=n_rx)
        except Exception as exc:
            print(f"[router-dashboard] note_cfr failed (non-fatal): {exc}",
                  file=sys.stderr, flush=True)

    def _record_position(self, state, node_id, position, sim_time_ns):
        """Update the view mobility (pos/velocity) and the bounded trail."""
        mob = state.view.node_info.get(node_id)
        if mob is None or position is None:
            return
        pos = [float(position.x), float(position.y), float(position.z)]
        prev_time = getattr(mob, "_last_time_ns", None)
        prev_pos = getattr(mob, "_last_pos", None)
        if prev_pos is not None and prev_time is not None and sim_time_ns > prev_time:
            dt_s = (sim_time_ns - prev_time) / 1e9
            if dt_s > 0:
                mob.velocity = [(p - q) / dt_s for p, q in zip(pos, prev_pos)]
        mob.pos = pos
        mob._last_time_ns = sim_time_ns
        mob._last_pos = pos
        history = mob.pos_history
        history[sim_time_ns] = tuple(pos)
        if len(history) > TRAIL_HISTORY_MAX:
            for key in sorted(history)[:-TRAIL_HISTORY_MAX]:
                del history[key]

    def _init_config(self, init) -> dict:
        """Dashboard config dict derived from the SimInitMessage.

        Design rule (owner, 2026-12-24): only fields that are generically
        present on the wire (SimInitMessage) or passed via the router's CLI
        are mapped here. Worker runtime state (active rt_mode, depth, samples,
        parallel links, mobility bbox) is NOT fabricated; the isolated worker
        reports its measured RT backend separately (see :meth:`opened`).
        """
        has_field = getattr(init, "HasField", None)

        def _array(msg):
            if msg is None:
                return None
            try:
                return {"num_rows": int(msg.num_rows), "num_cols": int(msg.num_cols),
                        "vertical_spacing": float(msg.vertical_spacing),
                        "horizontal_spacing": float(msg.horizontal_spacing),
                        "pattern": str(msg.pattern), "polarization": str(msg.polarization)}
            except Exception:
                return None

        def _sub(name):
            # proto3 message field: HasField gates presence; an unset field
            # reads as a default instance, so treat "absent" as None. Stubs
            # without HasField fall back to a plain attribute read.
            if has_field is not None:
                try:
                    if not has_field(name):
                        return None
                except Exception:
                    return None
            return getattr(init, name, None)

        tx_array = _array(_sub("tx_array"))
        rx_array = _array(_sub("rx_array"))
        randomness = _sub("randomness")
        seed = int(getattr(init, "seed", 0) or 0)
        # Explicit stream IDs (randomness) reserve independent RT/mobility
        # domains; absent randomness keeps the legacy seed-only behavior.
        mobility_seed, rt_seed = seed, None
        if randomness is not None:
            try:
                mobility_seed = int(randomness.mobility_stream)
                rt_seed = int(randomness.rt_stream)
            except Exception:
                pass
        cfg = {
            "scene_file": init.scene_fname,
            "seed": seed,
            "frequency_mhz": int(init.frequency),
            # UI reads bandwidth_mhz; the wire field is channel_bw (was a
            # key mismatch: router emitted channel_bw_mhz, UI showed "—").
            "bandwidth_mhz": int(init.channel_bw),
            "fft_size": int(init.fft_size),
            "subcarrier_spacing_hz": int(init.subcarrier_spacing),
            "mode": int(init.mode),
            "sub_mode": int(init.sub_mode),
            "fixed_coherence_time_ms": int(init.fixed_coherence_time_ms),
            "time_evo_model": init.time_evo_model,
            "num_nodes": len(init.nodes),
            "tx_array": tx_array,
            "rx_array": rx_array,
            "seeds": {"mobility": mobility_seed, "rt": rt_seed},
            "source": "router",
        }
        # NOTE: no "rt" block here on purpose. The collector's live pull
        # builds the whole rt bundle from the env view (backend/uses_gpu from
        # the worker report, fast from the CLI) via config.setdefault("rt",
        # ...). Seeding a partial rt block in note_init would make that
        # setdefault a no-op and hide the worker-reported backend.
        return cfg

    # ------------------------------------------------------------ HTTP helpers

    def _default_state(self) -> Optional["_SessionState"]:
        """Newest active session, else the most recently closed one (locked)."""
        with self._lock:
            if self._active:
                return self._sessions.get(self._active[-1])
            return self._last_state

    def _live_collectors(self) -> list:
        """Collectors of all active + retained (recent) sessions (locked)."""
        with self._lock:
            states = [self._sessions.get(n) for n in self._active]
            states += list(self._recent.values())
        return [s.collector for s in states if s is not None and s.collector is not None]

    def _session_info(self, state: "_SessionState") -> dict:
        """Compact per-session metadata for /api/sessions and the UI tabs.

        Lightweight on purpose (the UI polls this for the tab bar): uses the
        collector's cheap ``counters()`` + ``config_snapshot()`` rather than a
        full ``snapshot()``.
        """
        col = state.collector
        cfg = col.config_snapshot() if col is not None else {}
        rt = (cfg.get("rt") or {}) if isinstance(cfg, dict) else {}
        counters = col.counters() if col is not None else {}
        sim_time_ns = counters.get("sim_time_ns") or cfg.get("sim_time_ns") or 0
        return {
            "number": state.number,
            "status": state.status,
            "scene": getattr(state.init, "scene_fname", None),
            "mode": cfg.get("mode"),
            "sub_mode": cfg.get("sub_mode"),
            "opened_at": state.opened_at,
            "closed_at": state.closed_at,
            "requests": counters.get("csi_requests_total"),
            "sim_time_s": round(sim_time_ns / 1e9, 3) if sim_time_ns else None,
            "rt_mode": rt.get("rt_mode"),
            # Whether this session's env exposes an rt_mode setter. Now True
            # for both in-process (SionnaEnv.set_rt_mode) and isolated
            # (IsolatedSession.set_rt_mode over the worker control channel)
            # sessions; the UI uses this to render the RT panel read-only when
            # control is off.
            "rt_control": self._rt_mode_control,
        }

    def _sessions_provider(self) -> dict:
        """Payload for GET /api/sessions (thread-safe snapshot of the registry)."""
        with self._lock:
            active = [self._sessions.get(n) for n in self._active]
            recent = list(self._recent.values())
            default = self._sessions.get(self._active[-1]) if self._active else self._last_state
        states = [s for s in (active + recent) if s is not None]
        # Newest first so the UI tab order matches the router's recency.
        states.sort(key=lambda s: s.number, reverse=True)
        return {
            "default": default.number if default is not None else None,
            "sessions": [self._session_info(s) for s in states],
        }

    def _resolve_session(self, number):
        """Resolve ``?session=N`` (None = default) to a session context.

        Returns a lightweight object with ``.collector``, ``.trajectory()``,
        ``.walls()``, ``.info`` and ``.rt_mode_setter``; None when the session
        is unknown (the HTTP layer turns that into a 404). Active sessions win
        over the retained ring; an unknown number falls back to the default so
        a stale UI selection degrades gracefully instead of erroring.
        """
        state = None
        with self._lock:
            if number is not None:
                state = self._sessions.get(number)
                if state is None:
                    state = self._recent.get(number)
            if state is None:
                state = self._default_state()
        if state is None:
            return None
        return _SessionContext(self, state)

    def _env_provider(self):
        """Default session's env view (None when idle).

        After the last session closes, the final view is retained (via
        ``_last_state``) so the map keeps showing the completed run for
        review; only a router restart resets it to None.
        """
        state = self._default_state()
        return state.view if state is not None else None

    def _walls_for(self, state) -> dict:
        scene = getattr(state.init, "scene_fname", "") if state is not None else ""
        if not self._model_folder or not scene:
            return {"segments": [], "bbox": None, "meshes": 0,
                    "note": "router model folder or scene not known yet"}
        import os
        return self._walls.get(os.path.join(self._model_folder, scene))

    def _walls_provider(self) -> Callable[[], dict]:
        def get() -> dict:
            return self._walls_for(self._default_state())
        return get

    def _walls_provider_for(self, number) -> Callable[[], dict]:
        def get() -> dict:
            state = None
            with self._lock:
                if number is not None:
                    state = self._sessions.get(number) or self._recent.get(number)
                if state is None:
                    state = self._default_state()
            return self._walls_for(state)
        return get

    def _rt_mode_setter(self):
        if not self._rt_mode_control:
            return None

        def set_mode(mode: int, session: int = None) -> dict:
            state = None
            with self._lock:
                if session is not None:
                    state = self._sessions.get(session)
                if state is None and self._active:
                    state = self._sessions.get(self._active[-1])
            env = getattr(state, "env", None) if state is not None else None
            if env is None:
                raise RuntimeError("router session env not available yet")
            setter = getattr(env, "set_rt_mode", None)
            if setter is None:
                raise RuntimeError("router session env does not support rt_mode switching")
            # The worker call can block for seconds (it serializes behind any
            # in-flight CSI request via IsolatedSession's lock), so the
            # dashboard lock is NOT held across it — HTTP/SSE readers must
            # never queue behind the worker pipe. After the ack, re-acquire
            # the lock and mirror the active mode onto the session view so the
            # next SSE snapshot (built live from the view) shows the switched
            # bundle instead of the initial one from the startup handshake.
            # IsolatedSession.set_rt_mode already journaled the command, so a
            # worker restart re-applies it; the view mirror is the live display
            # half of that.
            preset = setter(mode)
            with self._lock:
                state.view.rt_mode = mode
            return preset
        return set_mode


class _SessionContext:
    """Per-session view handed to the HTTP layer by ``_resolve_session``.

    Bundles the session's collector and the providers the dashboard endpoints
    need (trajectory, walls, rt_mode) so the HTTP server stays decoupled from
    the router's session registry. Duck-typed: ``http_server`` only reads these
    attributes, it never imports this class.
    """

    def __init__(self, dashboard: "RouterDashboard", state: "_SessionState"):
        self._dashboard = dashboard
        self._state = state
        self.number = state.number
        self.status = state.status
        self.collector = state.collector
        self.info = dashboard._session_info(state)

    def trajectory(self, max_points: int = 300) -> dict:
        if self.collector is None:
            return {"nodes": [], "sim_time_ns": None, "note": "session has no collector"}
        return self.collector.trajectory(max_points=max_points)

    def walls(self) -> dict:
        return self._dashboard._walls_for(self._state)

    @property
    def rt_mode_setter(self):
        # Per-session RT control. None when rt_mode_control is off; otherwise
        # the generic setter — works for in-process SionnaEnv and for isolated
        # IsolatedSession (worker control channel, "\x02" prefix).
        return self._dashboard._rt_mode_setter()