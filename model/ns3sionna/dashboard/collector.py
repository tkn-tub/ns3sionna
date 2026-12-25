"""Metrics collector for the ns3sionna server dashboard.

Thread-safe: the ZMQ request loop PUSHES events (note_*); the HTTP thread PULLS
snapshots (snapshot()) and reads live server state through an env_provider
callable. All mutable state lives behind a single lock; snapshots are copies.

Stdlib-only core so the module is unit-testable without the Sionna/Mitsuba
stack; the MI-based effective-SNR metric (snr_metric) is an optional numpy
import that degrades to a documented note when unavailable.
"""
from __future__ import annotations

import re
import threading
import time
from collections import deque
from typing import Any, Callable, Optional

try:  # numpy-backed metric; the collector stays importable without it
    from .snr_metric import su_mimo_effective_snr_db
except Exception:  # pragma: no cover - env without numpy
    su_mimo_effective_snr_db = None

# Rate window for "CSI computations per minute".
CSI_WINDOW_S = 60.0
# Sparkline history: 5-second buckets covering ~120 s.
HISTORY_BUCKETS = 24
BUCKET_S = 5.0
# Latency ring: same size as the server's own `last_call_times` deque.
LATENCY_RING = 10
# Event ring bound (≈ 40 req/s * 150 s headroom).
EVENTS_MAXLEN = 8000
# Max trail points per node in the map payload (downsampled, first/last kept).
TRAIL_MAX_POINTS = 300
# Per-link ring of MI-based effective-SNR samples (sim ns, dB, bit/s/Hz).
SNR_RING = 1200
# Series points per link in the snapshot payload (downsampled, first/last kept).
SNR_SERIES_MAX_POINTS = 300
# Fallbacks when the scenario YAML is not readable (documented defaults;
# used only as a fallback, the YAML value wins when present).
SNR_DEFAULT_NOISE_FIGURE_DB = 7.0
SNR_DEFAULT_TX_POWER_DBM = 20.0


def _yaml_scalar(path: Optional[str], key: str) -> Optional[float]:
    """First float of `key: {value: <num>, ...}` in a scenario YAML (stdlib
    regex; the scenario-YAML convention). None on any problem."""
    if not path:
        return None
    try:
        with open(path, "r", encoding="utf-8") as fh:
            text = fh.read()
    except Exception:
        return None
    m = re.search(rf"^\s*{re.escape(key)}:\s*\{{\s*value:\s*([-+0-9.eE]+)",
                  text, re.MULTILINE)
    if not m:
        return None
    try:
        return float(m.group(1))
    except ValueError:
        return None


def _downsample_snr(points: list, max_points: int) -> list:
    """[[t_s, snr_db, mi], ...] uniformly downsampled (first/last always kept).
    ``points`` are (sim_time_ns, snr_db|None, mi|None) tuples."""
    n = len(points)
    if n <= max_points:
        idxs = list(range(n))
    else:
        step = -(-n // max_points)  # ceil division
        idxs = list(range(0, n, step))
        if idxs[-1] != n - 1:
            idxs.append(n - 1)
    out = []
    for i in idxs:
        t_ns, db, mi = points[i]
        out.append([round(t_ns / 1e9, 6),
                    None if db is None else round(db, 3),
                    None if mi is None else round(mi, 4)])
    return out


def _downsample_trail(pos_history, max_points: int) -> list:
    """[x, y] trail from a pos_history dict {sim_time: pos}, uniformly
    downsampled to <= max_points points (first and last always kept)."""
    if not pos_history:
        return []
    try:
        keys = sorted(pos_history.keys())
        n = len(keys)
        if n <= max_points:
            idxs = list(range(n))
        else:
            step = -(-n // max_points)  # ceil division
            idxs = list(range(0, n, step))
            if idxs[-1] != n - 1:
                idxs.append(n - 1)
        pts = []
        for i in idxs:
            p = pos_history[keys[i]]
            pts.append([float(p[0]), float(p[1])])
        return pts
    except Exception:
        return []


def _percentile(sorted_vals: list[float], q: float) -> Optional[float]:
    """Nearest-rank percentile of a non-empty sorted list."""
    if not sorted_vals:
        return None
    idx = max(0, min(len(sorted_vals) - 1, int(round(q * (len(sorted_vals) - 1)))))
    return sorted_vals[idx]


class MetricsCollector:
    """Collects CSI/latency events and pulls live state from the server env."""

    def __init__(self, env_provider: Optional[Callable[[], Any]] = None,
                 zmq_port: int = 5555, scenario_yaml: Optional[str] = None):
        self._lock = threading.Lock()
        self._env_provider = env_provider
        self._zmq_port = int(zmq_port)
        self._scenario_yaml = scenario_yaml

        self._t0 = time.time()
        self._state = "waiting"          # waiting | initialized | closing
        self._config: dict = {}          # proto-derived config (note_init)
        self._last_csi_meta: Optional[dict] = None
        self._last_error: Optional[str] = None
        # Realized CSI antenna dimensions {n_tx, n_rx, n_sc} from the first
        # valid CFR observed on the wire (router note_cfr -> note_csi_request).
        # None until the first CFR -> the UI renders "—". This is what the
        # channel response actually carries (SISO -> 1x1), distinct from the
        # SimInit AntennaArrayConfig (configured geometry, may be absent).
        self._csi_dims: Optional[dict] = None

        self._events: deque = deque(maxlen=EVENTS_MAXLEN)   # (ts, links, latency_s)
        self._latencies: deque = deque(maxlen=LATENCY_RING)  # seconds
        self._csi_requests_total = 0
        self._links_total = 0
        self._csi_samples_total = 0
        # Look-ahead derived router-side from the protobuf reply (number of
        # ChannelState entries = LAH depth in time steps). Works for in-process
        # AND isolated sessions, where the server env's own _lookahead_*
        # counters are not mirrored. current/peak track depth*n_rx (the server's
        # state accounting); depth is the raw time-step count.
        self._lookahead_states_current = 0
        self._lookahead_states_peak = 0
        self._lookahead_depth = 0
        self._gpu: Optional[dict] = None
        self._cpu: Optional[dict] = None
        # MI-based effective SNR (server-side metric, see snr_metric.py):
        # per-link ring of (sim_time_ns, snr_db, mi) + resolved parameters +
        # the latest full metric per link (wb loss / reference SNR / rank).
        self._snr_rings: dict = {}
        self._snr_latest: dict = {}
        self._snr_params: Optional[dict] = None
        self._snr_note: Optional[str] = None
        # Per-link ring of wideband channel loss (dB) samples, keyed by rx node
        # id. This is the TX-power-independent link metric the dashboard panel
        # plots (channel gain = -wb_loss_db); it comes straight from the raw CFR
        # (wb_loss_db = -10*log10(mean|h|^2)) and needs no TX power / noise
        # figure / MIMO-mode assumption. Tuples are (sim_time_ns, wb_loss_db, mi)
        # so the existing _downsample_snr can reuse them.
        self._wb_rings: dict = {}
        # Node ids seen as downlink receivers (rx) via note_link_cfr. The map
        # uses this to tell STAs from APs: a node that receives downlink CFR is
        # a STA; a node that never does (the transmitter side) is an AP. This
        # replaces the old "ConstantMobility => AP" heuristic, which mislabels a
        # STATIC STA as an AP (e.g. the Munich demo: AP and STA are both
        # ConstantMobility, so both used to render as "AP").
        self._rx_ids: set = set()
        # AP node id resolved from the server env (the sole ConstantMobility
        # node), used to tell downlink from uplink CFR. None until the env is
        # readable; see _resolve_ap_id. In the 5-STA Munich demo the AP is the
        # only ConstantMobility node, so uplink ACK requests (tx=STA) must NOT
        # mark the AP as a STA receiver (that mislabelled the AP as "STA5").
        self._ap_id: Optional[int] = None
        self._ap_id_resolved = False

    # ------------------------------------------------------------------ push

    def note_init(self, config: dict) -> None:
        with self._lock:
            self._config = dict(config)
            self._state = "initialized"

    def note_csi_request(self, num_links: int, latency_s: float,
                         sim_time_ns: Optional[int] = None,
                         meta: Optional[dict] = None,
                         num_samples: Optional[int] = None,
                         csi_dims: Optional[dict] = None) -> None:
        """One compute_cfr call finished (success OR error path).

        ``csi_dims`` (optional) carries the realized antenna dimensions
        ``{n_tx, n_rx, n_sc}`` of a valid CFR seen in this reply. The router
        derives them from the wire (``_cfr_matrix``); storing the first ones
        lets the config panel show what the channel response actually carries
        (SISO -> 1x1) without waiting for a downlink-only sample.
        """
        now = time.time()
        with self._lock:
            self._events.append((now, int(num_links), float(latency_s)))
            self._latencies.append(float(latency_s))
            self._csi_requests_total += 1
            self._links_total += int(num_links)
            if num_samples is not None:
                self._csi_samples_total += int(num_samples)
            if sim_time_ns is not None:
                self._config["sim_time_ns"] = int(sim_time_ns)
            if meta is not None:
                self._last_csi_meta = dict(meta)
            if csi_dims is not None:
                self._csi_dims = dict(csi_dims)

    def note_lookahead_states(self, depth: int, n_rx: int = 1) -> None:
        """Record the look-ahead depth of one CFR reply (router feed).

        ``depth`` is the number of ``ChannelState`` entries (the LAH depth in
        time steps). The server's own accounting is ``depth * n_rx`` predicted
        node states (see ``mobility_storage_statistics``), so current/peak track
        that product; the raw ``depth`` is kept for the dashboard's depth
        readout. Never raises.
        """
        try:
            depth = int(depth)
            n_rx = max(1, int(n_rx))
        except (TypeError, ValueError):
            return
        states = depth * n_rx
        with self._lock:
            self._lookahead_depth = depth
            self._lookahead_states_current = states
            if states > self._lookahead_states_peak:
                self._lookahead_states_peak = states

    def counters(self) -> dict:
        """Lightweight KPI counters (cheap; for /api/sessions payloads).

        Unlike :meth:`snapshot` this does no windowing/pruning or live env
        pull, so the session-list endpoint stays cheap even with many sessions.
        """
        with self._lock:
            return {
                "csi_requests_total": self._csi_requests_total,
                "csi_samples_total": self._csi_samples_total,
                "links_total": self._links_total,
                "sim_time_ns": self._config.get("sim_time_ns"),
                "state": self._state,
            }

    def note_error(self, message: str) -> None:
        with self._lock:
            self._last_error = str(message)

    def note_link_cfr(self, rx_id, h, sim_time_ns: int, tx_node=None) -> None:
        """One raw CFR [n_rx, n_tx, n_sc] for the MI-based SNR metric.

        Called from the server's CFR hot path. Computes the metric
        here (server thread) and keeps only the small result ring. Never raises.

        ``tx_node`` (optional) lets the collector ignore
        UPLINK links: in P2MP mode every request computes tx -> (all other
        nodes), so an uplink ACK (tx=STA) would otherwise mark the AP as a
        downlink receiver and the map would render the AP as a STA. When
        ``tx_node`` is given and resolves to a non-AP transmitter the sample is
        dropped (role + metric). ``tx_node=None`` keeps the legacy behaviour
        (every receiver is a STA), so the unit tests and an unpatched server
        are unaffected.
        """
        if tx_node is not None:
            ap_id = self._resolve_ap_id()
            try:
                is_uplink = ap_id is not None and int(tx_node) != int(ap_id)
            except (TypeError, ValueError):
                is_uplink = False
            if is_uplink:
                return  # uplink CFR: not a downlink receiver, skip role + metric
        # Receiving a downlink CFR marks this node as a STA (receiver), regardless
        # of whether the SNR metric below succeeds. Record it up front so the
        # map can tell STAs from APs even when the metric is not (yet) resolvable.
        with self._lock:
            try:
                self._rx_ids.add(int(rx_id))
            except (TypeError, ValueError):
                self._rx_ids.add(rx_id)
        params = self._snr_params_resolved()
        if params is None or su_mimo_effective_snr_db is None:
            return  # note already set by the resolver / import guard
        try:
            res = su_mimo_effective_snr_db(h, params["subcarrier_spacing_hz"],
                                           params["tx_power_dbm"], params["noise_figure_db"])
        except Exception:
            return  # metric is best-effort; snapshot carries its own note
        if res.get("note"):
            with self._lock:
                self._snr_note = res["note"]
        # Wideband channel loss (dB): the TX-power-independent link metric the
        # dashboard panel plots (channel gain = -wb_loss_db). Recorded from the
        # raw CFR regardless of whether the effective-SNR metric resolves, so the
        # panel does not depend on TX power / noise figure / MIMO mode.
        wb = res.get("wb_loss_db")
        db = res.get("snr_eff_db")
        if wb is None and db is None:
            return  # nothing usable from this sample; the note explains why
        with self._lock:
            if wb is not None:
                wb_ring = self._wb_rings.setdefault(rx_id, deque(maxlen=SNR_RING))
                wb_ring.append((int(sim_time_ns), wb, res.get("mi_bps_hz")))
            if db is not None:
                ring = self._snr_rings.setdefault(rx_id, deque(maxlen=SNR_RING))
                ring.append((int(sim_time_ns), db, res.get("mi_bps_hz")))
            self._snr_latest[rx_id] = res

    @staticmethod
    def _mob_class(mob) -> str:
        """Mobility class name of a server node (best effort, never raises)."""
        try:
            return type(mob).__name__
        except Exception:
            return ""

    def _resolve_ap_id(self) -> Optional[int]:
        """AP node id = the sole ConstantMobility node in the server env.

        In the current demo family (Munich 5-STA SISO) the AP is the only
        ConstantMobility node and every STA uses RandomWalkMobility, so this
        identifies the AP unambiguously and lets note_link_cfr drop uplink
        samples. Resolution is attempted at most once; while the env is not
        readable yet (or the rule is ambiguous: 0 or 2+ ConstantMobility nodes,
        e.g. the old static-STA Munich demo) it returns None and the caller
        falls back to the legacy "every receiver is a STA" behaviour.
        """
        if self._ap_id_resolved:
            return self._ap_id
        env = None
        try:
            env = self._env_provider() if self._env_provider else None
        except Exception:
            env = None
        if env is None:
            return None  # not readable yet -> retry on the next link
        try:
            node_info = getattr(env, "node_info", {}) or {}
            const_ids = [nid for nid, mob in node_info.items()
                         if self._mob_class(mob) == "ConstantMobility"]
        except Exception:
            return None  # retry on the next link
        self._ap_id_resolved = True
        if len(const_ids) == 1:
            try:
                self._ap_id = int(const_ids[0])
            except (TypeError, ValueError):
                self._ap_id = const_ids[0]
        else:
            self._ap_id = None  # ambiguous -> legacy behaviour
        return self._ap_id

    def _snr_params_resolved(self) -> Optional[dict]:
        """Resolve metric parameters once (sim_init spacing + scenario YAML).

        Returns None (and records a note) until sim_init provided the
        subcarrier spacing; falls back to sourced defaults for TX power / noise
        figure when the scenario YAML is unreadable.
        """
        if self._snr_params is not None:
            return self._snr_params
        config = self.config_snapshot()
        df_hz = config.get("subcarrier_spacing_hz")
        if not df_hz:
            with self._lock:
                self._snr_note = "waiting for sim_init (subcarrier spacing)"
            return None
        nf = _yaml_scalar(self._scenario_yaml, "noise_figure_db")
        tx = _yaml_scalar(self._scenario_yaml, "ap_tx_power_dbm")
        notes = []
        if nf is None:
            nf = SNR_DEFAULT_NOISE_FIGURE_DB
            notes.append(f"noise figure fallback {nf} dB (YAML unreadable)")
        if tx is None:
            tx = SNR_DEFAULT_TX_POWER_DBM
            notes.append(f"TX power fallback {tx} dBm (YAML unreadable)")
        self._snr_params = {
            "subcarrier_spacing_hz": float(df_hz),
            "noise_figure_db": float(nf),
            "tx_power_dbm": float(tx),
            "scenario_yaml": self._scenario_yaml,
        }
        if notes:
            with self._lock:
                self._snr_note = "; ".join(notes)
        return self._snr_params

    def snr_metric_snapshot(self) -> dict:
        """Snapshot copy of the effective-SNR rings (thread-safe)."""
        with self._lock:
            params = dict(self._snr_params) if self._snr_params else None
            note = self._snr_note
            links = {}
            # Iterate over the union of SNR and wb-loss ring keys so a link still
            # appears if only one of the two rings has samples (e.g. the SNR
            # metric failed but the raw channel loss was still computed).
            for rx_id in set(self._snr_rings) | set(self._wb_rings):
                ring = self._snr_rings.get(rx_id, ())
                pts = list(ring)
                latest = pts[-1] if pts else None
                full = self._snr_latest.get(rx_id) or {}
                wb_pts = list(self._wb_rings.get(rx_id, ()))
                links[str(rx_id)] = {
                    "n_samples": len(pts),
                    "latest_sim_time_ns": latest[0] if latest else None,
                    "latest_snr_db": latest[1] if latest else None,
                    "latest_mi_bps_hz": latest[2] if latest else None,
                    "latest_wb_loss_db": full.get("wb_loss_db"),
                    "latest_reference_snr_db": full.get("reference_snr_db"),
                    "latest_min_channel_rank": full.get("min_channel_rank"),
                    "latest_per_stream_snr_db": full.get("per_stream_snr_db"),
                    "series": _downsample_snr(pts, SNR_SERIES_MAX_POINTS),
                    # TX-power-independent wideband channel-loss series (dB),
                    # plotted by the dashboard panel (channel gain = -wb_loss_db).
                    # Same (t_s, value, mi) tuple layout as "series".
                    "wb_loss_series": _downsample_snr(wb_pts, SNR_SERIES_MAX_POINTS),
                }
            return {"params": params, "links": links, "note": note}

    def note_closing(self) -> None:
        with self._lock:
            self._state = "closing"

    def config_snapshot(self) -> dict:
        """Copy of the sim_init-derived config (thread-safe)."""
        with self._lock:
            return dict(self._config)

    def trajectory(self, max_points: int = TRAIL_MAX_POINTS) -> dict:
        """Top-view node trails for the dashboard map (live pull from env).

        Each node: id, kind ("sta" if the node has been seen as a downlink
        receiver via note_link_cfr, else "ap"; mobility heuristic as a fallback
        before the first CFR), mobility class name, current pos/velocity, and a
        downsampled [x, y] trail from the node's recorded pos_history. Never
        raises.
        """
        out = {"nodes": [], "sim_time_ns": None, "note": None}
        env = None
        try:
            env = self._env_provider() if self._env_provider else None
        except Exception:
            env = None
        if env is None:
            out["note"] = "server env not available yet"
            return out
        try:
            out["sim_time_ns"] = self.config_snapshot().get("sim_time_ns")
            # Snapshot of the downlink-receiver ids (thread-safe). A node in this
            # set is a STA; any other node is treated as an AP (transmitter).
            with self._lock:
                rx_ids = set(self._rx_ids)
            node_info = getattr(env, "node_info", {}) or {}
            for node_id, mob in list(node_info.items()):
                try:
                    pos = [float(x) for x in mob.pos]
                    vel = [float(x) for x in mob.velocity]
                except Exception:
                    continue
                try:
                    nid = int(node_id)
                except (TypeError, ValueError):
                    nid = str(node_id)
                # Role: explicit receiver id wins. Before the first downlink CFR
                # arrives (rx_ids still empty) fall back to the mobility
                # heuristic so the apartment demo (mobile STAs) stays correct.
                if rx_ids:
                    kind = "sta" if nid in rx_ids else "ap"
                else:
                    kind = ("ap" if type(mob).__name__ == "ConstantMobility"
                            else "sta")
                out["nodes"].append({
                    "id": nid,
                    "kind": kind,
                    "mobility": type(mob).__name__,
                    "pos": pos,
                    "velocity": vel,
                    "trail": _downsample_trail(getattr(mob, "pos_history", None),
                                               max_points),
                })
        except Exception as exc:
            out["note"] = f"trajectory pull failed: {exc}"
        return out

    def set_gpu(self, gpu: Optional[dict]) -> None:
        with self._lock:
            self._gpu = gpu

    def set_cpu(self, cpu: Optional[dict]) -> None:
        with self._lock:
            self._cpu = cpu

    # ------------------------------------------------------------------ pull

    def snapshot(self) -> dict:
        """Full dashboard payload (JSON-serializable)."""
        now = time.time()
        with self._lock:
            events = list(self._events)
            latencies = list(self._latencies)
            config = dict(self._config)
            if self._scenario_yaml:
                config.setdefault("scenario_yaml", self._scenario_yaml)
            # Realized CSI dimensions (wire-derived, router note_cfr). Absent
            # until the first valid CFR -> the UI renders "—".
            if self._csi_dims is not None:
                config["csi_dims"] = dict(self._csi_dims)
            gpu = dict(self._gpu) if self._gpu else None
            cpu = dict(self._cpu) if self._cpu else None
            last_meta = dict(self._last_csi_meta) if self._last_csi_meta else None
            state = self._state

        # --- prune + rate window (outside the lock: local copies) ---
        cutoff_120 = now - (HISTORY_BUCKETS * BUCKET_S)
        events = [e for e in events if e[0] >= cutoff_120]
        cutoff_60 = now - CSI_WINDOW_S
        window_events = [(ts, links, lat) for ts, links, lat in events if ts >= cutoff_60]
        csi_per_min = len(window_events)
        r_req_60 = csi_per_min
        r_links_60 = sum(links for _, links, _ in window_events)

        # --- sparkline buckets (5 s) over the last 120 s ---
        rate_history: list = []
        latency_history: list = []
        links_history: list = []
        bucket_start = now - HISTORY_BUCKETS * BUCKET_S
        for b in range(HISTORY_BUCKETS):
            b0 = bucket_start + b * BUCKET_S
            b1 = b0 + BUCKET_S
            if b == HISTORY_BUCKETS - 1:
                # Last bucket: NO upper bound. An event recorded "now" can
                # carry ts == b1 (the clock may not tick between the last
                # note and this snapshot, and float rounding of bucket_start
                # shifts b1 slightly), which a half-open [b0, b1) test would
                # drop — making the freshest request vanish from the sparkline.
                in_bucket = [(ts, links, lat) for ts, links, lat in events
                             if ts >= b0]
            else:
                in_bucket = [(ts, links, lat) for ts, links, lat in events
                             if b0 <= ts < b1]
            n = len(in_bucket)
            rate_history.append([round(b0, 3), n * (60.0 / BUCKET_S)])  # per-minute
            if in_bucket:
                avg_ms = (sum(l for _, _, l in in_bucket) / n) * 1000.0
                latency_history.append([round(b0, 3), round(avg_ms, 2)])
                avg_links = sum(lk for _, lk, _ in in_bucket) / n
                links_history.append([round(b0, 3), round(avg_links, 2)])
            else:
                latency_history.append([round(b0, 3), None])
                links_history.append([round(b0, 3), None])

        # --- latency stats ---
        sorted_lat = sorted(latencies)
        latency_stats = {
            "last10_avg_s": (sum(sorted_lat) / len(sorted_lat)) if sorted_lat else None,
            "p50_s": _percentile(sorted_lat, 0.50),
            "p95_s": _percentile(sorted_lat, 0.95),
            "max_s": sorted_lat[-1] if sorted_lat else None,
            "window_n": len(sorted_lat),
        }

        # --- live pull from the server env (best effort; never raise) ---
        lookahead: dict = {"current_states": None, "peak_states": None,
                           "depth": None, "bytes": None, "peak_bytes": None}
        mobility: dict = {"history_entries": None, "history_bytes": None}
        nodes: list = []
        rt: dict = {}
        env = None
        try:
            env = self._env_provider() if self._env_provider else None
        except Exception:
            env = None
        if env is not None:
            try:
                cur = getattr(env, "_lookahead_current_states", 0) or 0
                peak = getattr(env, "_lookahead_peak_states", 0) or 0
                mode = getattr(env, "mode", None)
                sub_mode = getattr(env, "sub_mode", None)
                node_info = getattr(env, "node_info", {}) or {}
                n_rx = max(0, len(node_info) - 1)
                if mode is not None and mode != 3:
                    # Look-ahead states only exist in MODE_P2MP_LAH (mode 3);
                    # in other modes the server never fills them, so 0 would
                    # be misleading -> report "inactive" with the reason.
                    lookahead = {"current_states": None, "peak_states": None,
                                 "depth": None, "bytes": None, "peak_bytes": None,
                                 "note": (f"inactive: mode {mode} (P2MP) — look-ahead "
                                          f"requires mode 3 with constant-speed nodes")}
                else:
                    # Prefer the router-derived look-ahead (from the protobuf
                    # reply): in isolated mode the server env's own
                    # _lookahead_* counters are not mirrored router-side (they
                    # read 0), while the reply carries the real depth.
                    with self._lock:
                        r_cur = self._lookahead_states_current
                        r_peak = self._lookahead_states_peak
                        r_depth = self._lookahead_depth
                    if r_cur > int(cur):
                        cur = r_cur
                    if r_peak > int(peak):
                        peak = r_peak
                    depth = None
                    if mode == 3 and sub_mode and n_rx > 0:
                        derived = int(sub_mode) // int(n_rx)
                        # sub_mode is a placeholder (-1) until the first LAH
                        # compute; a negative derived depth means "no LAH
                        # observed yet" -> report None ("—"), not a negative.
                        if derived > 0:
                            depth = derived
                    if r_depth > 0:
                        # The router's depth (observed time steps) is the ground
                        # truth and wins over the sub_mode-derived configured
                        # value, which is a placeholder (e.g. -1) in the demo.
                        depth = r_depth
                    lookahead = {
                        "current_states": int(cur),
                        "peak_states": int(peak),
                        "depth": depth,
                        "bytes": 48 * int(cur),
                        "peak_bytes": 48 * int(peak),
                    }
                try:
                    stats = env.mobility_storage_statistics()
                    mobility = {"history_entries": stats.get("history_entries"),
                                "history_bytes": stats.get("history_bytes")}
                except Exception:
                    pass
                for node_id, mob in list(node_info.items()):
                    try:
                        pos = [round(float(x), 3) for x in mob.pos]
                        vel = [round(float(x), 3) for x in mob.velocity]
                        speed = round(float(sum(v * v for v in vel) ** 0.5), 3)
                        entries = mob.history_statistics().get("entries")
                        nodes.append({"id": int(node_id),
                                      "mobility": type(mob).__name__,
                                      "pos": pos, "velocity": vel,
                                      "speed": speed, "history_entries": entries})
                    except Exception:
                        nodes.append({"id": int(node_id) if str(node_id).lstrip("-").isdigit() else str(node_id),
                                      "mobility": type(mob).__name__,
                                      "pos": None, "velocity": None,
                                      "speed": None, "history_entries": None})
                # Design rule (owner, 2026-12-24): the dashboard may only show
                # what is generically known. A missing attribute (e.g. the
                # router's session view carries no rt_* state) must report
                # None -> the UI renders "—", NOT a fabricated False default
                # (which would claim "no (CPU)" while the worker runs on GPU).
                def _opt(attr, default=None):
                    val = getattr(env, attr, None)
                    if val is None:
                        return default
                    if isinstance(val, bool) or default is None or not isinstance(default, bool):
                        return val
                    return bool(val)

                rt = {
                    "backend": getattr(env, "rt_backend", None),
                    "uses_gpu": _opt("uses_gpu"),
                    # Active runtime RT bundle: 1=fast, 2=normal,
                    # 3=ultra. Live value: set_rt_mode() updates it between
                    # CSI requests, so the UI highlight follows the switch.
                    "rt_mode": getattr(env, "rt_mode", None),
                    "max_depth": getattr(env, "rt_max_depth", None),
                    "samples_per_src": getattr(env, "rt_samples_per_src", None),
                    # PathsBuffer cap per source (old server copies
                    # without the attribute report None, fail-soft like above)
                    "max_num_paths_per_src": getattr(env, "rt_max_num_paths_per_src", None),
                    "fast": _opt("rt_fast"),
                    "max_parallel_links": getattr(env, "rt_max_parallel_links", None),
                    "los": _opt("rt_los"),
                    "specular_reflection": _opt("rt_specular_reflection"),
                    "diffuse_reflection": _opt("rt_diffuse_reflection"),
                    "refraction": _opt("rt_refraction"),
                    "diffraction": _opt("rt_diffraction"),
                    "edge_diffraction": _opt("rt_edge_diffraction"),
                    "diffraction_lit_region": _opt("rt_diffraction_lit_region"),
                    "synthetic_array": _opt("rt_synthetic_array"),
                }
                config.setdefault("rt", rt)
                config.setdefault("mobility", {
                    "bbox_enabled": _opt("mobility_bbox_enabled"),
                    "bbox_margin_m": getattr(env, "mobility_bbox_margin", None),
                    "history_limit": getattr(env, "mobility_history_limit", None),
                    "equidistant_walk_steps": getattr(env, "equidistant_walk_steps", None),
                })
                limits = getattr(env, "resource_limits", None)
                if limits is not None:
                    try:
                        config.setdefault("resource_limits",
                                          {k: v for k, v in vars(limits).items()})
                    except Exception:
                        pass
            except Exception:
                pass

        sim_time_s = (config.get("sim_time_ns", 0) or 0) / 1e9
        wall_s = now - self._t0
        return {
            "server": {
                "zmq_port": self._zmq_port,
                "uptime_s": round(wall_s, 1),
                "state": state,
                "started_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(self._t0)),
                "last_error": self._last_error,
                "last_csi_meta": last_meta,
            },
            "runtime": {
                "csi_requests_total": self._csi_requests_total,
                "csi_samples_total": self._csi_samples_total,
                "links_total": self._links_total,
                "csi_per_min": csi_per_min,
                "sim_time_s": round(sim_time_s, 3),
                "wall_s": round(wall_s, 1),
                "speed_factor": round(sim_time_s / wall_s, 4) if wall_s > 0 else None,
                "latency": latency_stats,
                "lookahead": lookahead,
                "mobility": mobility,
                "gpu": gpu,
                "cpu": cpu,
                "rate_history": rate_history,
                "latency_history": latency_history,
                "links_history": links_history,
                "links_per_request_avg_60s": (round(r_links_60 / r_req_60, 2)
                                              if r_req_60 else None),
            },
            "config": config,
            "nodes": nodes,
            "snr_metric": self.snr_metric_snapshot(),
        }