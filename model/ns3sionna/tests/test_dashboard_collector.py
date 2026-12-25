"""Unit tests for dashboard.collector (stdlib-only, no Sionna needed)."""
import threading
import time

import numpy as np
import pytest

from dashboard.collector import (CSI_WINDOW_S, HISTORY_BUCKETS, LATENCY_RING,
                                       MetricsCollector)


def make_col(**kw):
    return MetricsCollector(zmq_port=5555, **kw)


class TestEmptySnapshot:
    def test_contract_fields(self):
        snap = make_col().snapshot()
        assert set(snap.keys()) == {"server", "runtime", "config", "nodes",
                                    "snr_metric"}
        assert snap["server"]["state"] == "waiting"
        assert snap["server"]["zmq_port"] == 5555
        assert snap["server"]["last_error"] is None
        assert snap["server"]["last_csi_meta"] is None
        r = snap["runtime"]
        for key in ("csi_requests_total", "csi_samples_total", "links_total",
                    "csi_per_min", "sim_time_s", "wall_s", "speed_factor",
                    "latency", "lookahead", "mobility", "gpu", "cpu",
                    "rate_history", "latency_history", "links_history",
                    "links_per_request_avg_60s"):
            assert key in r, key
        assert r["csi_per_min"] == 0
        assert r["links_per_request_avg_60s"] is None
        assert r["gpu"] is None
        assert r["cpu"] is None
        assert len(r["rate_history"]) == HISTORY_BUCKETS
        assert len(r["latency_history"]) == HISTORY_BUCKETS
        assert len(r["links_history"]) == HISTORY_BUCKETS
        assert snap["config"] == {}
        assert snap["nodes"] == []

    def test_latency_stats_empty(self):
        lat = make_col().snapshot()["runtime"]["latency"]
        assert lat["last10_avg_s"] is None
        assert lat["p50_s"] is None
        assert lat["p95_s"] is None
        assert lat["max_s"] is None
        assert lat["window_n"] == 0


class TestPushEvents:
    def test_counters_and_rate(self):
        col = make_col()
        for _ in range(5):
            col.note_csi_request(num_links=4, latency_s=0.025)
        r = col.snapshot()["runtime"]
        assert r["csi_requests_total"] == 5
        assert r["links_total"] == 20
        assert r["csi_per_min"] == 5
        assert r["latency"]["window_n"] == 5
        assert r["latency"]["last10_avg_s"] == pytest.approx(0.025)

    def test_rate_window_excludes_old_events(self):
        col = make_col()
        # one event far outside the 60 s window (inject via private deque;
        # injection bypasses the counters on purpose)
        with col._lock:
            col._events.append((time.time() - (CSI_WINDOW_S + 5.0), 1, 0.1))
        col.note_csi_request(num_links=1, latency_s=0.1)
        r = col.snapshot()["runtime"]
        # only the fresh event counts towards csi_per_min
        assert r["csi_per_min"] == 1
        # the injected event does not go through note_csi_request, so the
        # counter only sees the one real push
        assert r["csi_requests_total"] == 1

    def test_latency_ring_bounded(self):
        col = make_col()
        for i in range(LATENCY_RING + 5):
            col.note_csi_request(num_links=1, latency_s=float(i))
        r = col.snapshot()["runtime"]
        assert r["latency"]["window_n"] == LATENCY_RING
        # newest values kept: max == LATENCY_RING + 4
        assert r["latency"]["max_s"] == pytest.approx(float(LATENCY_RING + 4))

    def test_percentiles(self):
        col = make_col()
        for i in range(1, 11):  # 1..10 seconds
            col.note_csi_request(num_links=1, latency_s=float(i))
        lat = col.snapshot()["runtime"]["latency"]
        assert lat["last10_avg_s"] == pytest.approx(5.5)
        assert lat["max_s"] == pytest.approx(10.0)
        assert lat["p50_s"] is not None and 4.0 <= lat["p50_s"] <= 7.0

    def test_links_per_request_avg(self):
        col = make_col()
        # P2MP-like pattern: 4 links per request, plus one single-link request
        for _ in range(3):
            col.note_csi_request(num_links=4, latency_s=0.02)
        col.note_csi_request(num_links=1, latency_s=0.01)
        r = col.snapshot()["runtime"]
        # (3*4 + 1) / 4 requests = 3.25
        assert r["links_per_request_avg_60s"] == pytest.approx(3.25)
        # the fresh bucket carries the same average
        fresh = [v for _, v in r["links_history"] if v is not None]
        assert fresh and fresh[-1] == pytest.approx(3.25)

    def test_latest_event_at_bucket_edge_is_kept(self, monkeypatch):
        # Regression: when the clock does not tick between note_csi_request
        # and snapshot(), the newest event's ts can equal the last bucket's
        # upper bound exactly; a half-open [b0, b1) test then dropped it and
        # the freshest request vanished from the sparkline (the flakiness
        # behind test_links_per_request_avg). Freezing time makes ts == b1
        # deterministic: the last bucket must keep the event.
        frozen = 1_800_000_000.5   # within [2^30, 2^31): (T-120)+120 == T exactly
        monkeypatch.setattr(time, "time", lambda: frozen)
        col = make_col()
        col.note_csi_request(num_links=2, latency_s=0.01)
        r = col.snapshot()["runtime"]
        fresh = [v for _, v in r["links_history"] if v is not None]
        assert fresh and fresh[-1] == pytest.approx(2.0)

    def test_sim_time_and_meta(self):
        col = make_col()
        col.note_csi_request(num_links=2, latency_s=0.01,
                             sim_time_ns=3_000_000_000,
                             meta={"tc_ms": 12.5, "links": 2}, num_samples=7)
        snap = col.snapshot()
        assert snap["runtime"]["sim_time_s"] == pytest.approx(3.0)
        assert snap["server"]["last_csi_meta"] == {"tc_ms": 12.5, "links": 2}
        assert snap["runtime"]["csi_samples_total"] == 7


class TestStateAndConfig:
    def test_note_init_sets_state_and_config(self):
        col = make_col()
        col.note_init({"scene_file": "apartment.xml", "mode": 3, "sub_mode": 128})
        snap = col.snapshot()
        assert snap["server"]["state"] == "initialized"
        assert snap["config"]["scene_file"] == "apartment.xml"
        assert snap["config"]["mode"] == 3

    def test_note_closing(self):
        col = make_col()
        col.note_init({"scene_file": "x.xml"})
        col.note_closing()
        assert col.snapshot()["server"]["state"] == "closing"

    def test_note_error(self):
        col = make_col()
        col.note_error("boom")
        assert col.snapshot()["server"]["last_error"] == "boom"

    def test_scenario_yaml_merged(self):
        col = make_col(scenario_yaml="config/scenario.yaml")
        assert col.snapshot()["config"]["scenario_yaml"] == "config/scenario.yaml"

    def test_init_config_is_copied(self):
        col = make_col()
        cfg = {"scene_file": "a.xml"}
        col.note_init(cfg)
        cfg["scene_file"] = "b.xml"  # mutate the caller's dict
        assert col.snapshot()["config"]["scene_file"] == "a.xml"


# --- fake server env for the live-pull path ---------------------------------

class FakeMob:
    def __init__(self, pos, vel, entries=3, bytes_=96):
        self.pos = list(pos)
        self.velocity = list(vel)
        self._entries = entries
        self._bytes = bytes_

    def history_statistics(self):
        return {"entries": self._entries, "bytes": self._bytes}


class FakeEnv:
    mode = 3
    sub_mode = 128
    _lookahead_current_states = 8
    _lookahead_peak_states = 16
    node_info = {
        0: FakeMob([1.0, 2.0, 3.0], [0.5, 0.0, 0.0]),
        1: FakeMob([4.0, 5.0, 1.0], [0.0, 0.0, 0.0]),
    }
    rt_backend = "cuda_ad_mono_polarized"
    uses_gpu = True
    rt_mode = 2
    rt_max_depth = 5
    rt_samples_per_src = 10 ** 6
    rt_max_num_paths_per_src = 10 ** 6
    rt_fast = False
    rt_max_parallel_links = 128
    rt_los = True
    rt_specular_reflection = True
    rt_diffuse_reflection = True
    rt_refraction = True
    rt_diffraction = True
    rt_edge_diffraction = True
    rt_diffraction_lit_region = True
    rt_synthetic_array = False
    mobility_bbox_enabled = True
    mobility_bbox_margin = 1.0
    mobility_history_limit = 1024
    equidistant_walk_steps = 0

    def mobility_storage_statistics(self):
        return {"history_entries": 6, "history_bytes": 192}


class TestLivePull:
    def test_lookahead_and_nodes(self):
        col = make_col(env_provider=lambda: FakeEnv())
        snap = col.snapshot()
        la = snap["runtime"]["lookahead"]
        assert la["current_states"] == 8
        assert la["peak_states"] == 16
        assert la["bytes"] == 48 * 8
        assert la["peak_bytes"] == 48 * 16
        # depth = sub_mode // (n_nodes - 1) = 128 // 1 = 128
        assert la["depth"] == 128
        assert snap["runtime"]["mobility"] == {"history_entries": 6,
                                               "history_bytes": 192}
        nodes = snap["nodes"]
        assert len(nodes) == 2
        by_id = {n["id"]: n for n in nodes}
        assert by_id[0]["speed"] == pytest.approx(0.5)
        assert by_id[1]["speed"] == 0.0
        assert by_id[0]["mobility"] == "FakeMob"
        assert by_id[0]["pos"] == [1.0, 2.0, 3.0]

    def test_lookahead_inactive_for_non_lah_mode(self):
        class P2MPEnv(FakeEnv):
            mode = 2  # P2MP: server never fills the look-ahead states
        col = make_col(env_provider=lambda: P2MPEnv())
        la = col.snapshot()["runtime"]["lookahead"]
        # 0 would be misleading -> None + explicit reason
        assert la["current_states"] is None
        assert la["peak_states"] is None
        assert la["depth"] is None
        assert la["bytes"] is None and la["peak_bytes"] is None
        assert "mode 2" in la["note"] and "mode 3" in la["note"]

    def test_negative_sub_mode_depth_clamps_to_none(self):
        # The demo's server reports sub_mode=-1 (placeholder until the first
        # LAH compute): a negative derived depth must read as None ("—"),
        # not "-1".
        class PlaceholderSubMode(FakeEnv):
            sub_mode = -1
        col = make_col(env_provider=lambda: PlaceholderSubMode())
        la = col.snapshot()["runtime"]["lookahead"]
        assert la["depth"] is None
        # Server-side state accounting is untouched (FakeEnv reports 8/16).
        assert la["current_states"] == 8 and la["peak_states"] == 16
        # Once the router observes a genuine LAH reply, its depth wins.
        col.note_lookahead_states(256, n_rx=1)
        la = col.snapshot()["runtime"]["lookahead"]
        assert la["depth"] == 256
        assert la["current_states"] == 256 and la["peak_states"] == 256

    def test_rt_config_merged(self):
        col = make_col(env_provider=lambda: FakeEnv())
        rt = col.snapshot()["config"]["rt"]
        assert rt["backend"] == "cuda_ad_mono_polarized"
        assert rt["uses_gpu"] is True
        assert rt["max_depth"] == 5
        # The PathsBuffer cap per source is part of the live bundle
        assert rt["max_num_paths_per_src"] == 10 ** 6

    def test_rt_config_old_server_without_buffer_cap(self):
        # fail-soft: server copies without rt_max_num_paths_per_src report None
        class EnvNoCap(FakeEnv):
            rt_max_num_paths_per_src = None
        col = make_col(env_provider=lambda: EnvNoCap())
        assert col.snapshot()["config"]["rt"]["max_num_paths_per_src"] is None

    def test_rt_mode_passthrough(self):
        # The active runtime bundle is live from env.rt_mode
        col = make_col(env_provider=lambda: FakeEnv())
        rt = col.snapshot()["config"]["rt"]
        assert rt["rt_mode"] == 2

        class EnvNoMode(FakeEnv):
            rt_mode = None  # env without rt_mode support (old server copy)
        col2 = make_col(env_provider=lambda: EnvNoMode())
        assert col2.snapshot()["config"]["rt"]["rt_mode"] is None

    def test_missing_bool_rt_attrs_report_none_not_false(self):
        # Design rule (owner, 2026-12-24): a missing attribute (e.g. the
        # router's isolated-session view, which carries no rt_* state) must
        # report None so the UI renders "—" — NOT a fabricated False default
        # that would claim "no (CPU)" while the worker runs on an H100.
        class RouterView:
            node_info = {}
            mode = None
            sub_mode = None
            # deliberately NO rt_backend / uses_gpu / rt_fast / rt_los / ...

        col = make_col(env_provider=lambda: RouterView())
        cfg = col.snapshot()["config"]
        assert cfg["rt"]["backend"] is None
        assert cfg["rt"]["uses_gpu"] is None
        assert cfg["rt"]["fast"] is None
        assert cfg["rt"]["los"] is None
        assert cfg["mobility"]["bbox_enabled"] is None

    def test_env_provider_failure_is_soft(self):
        def bad():
            raise RuntimeError("env exploded")
        col = make_col(env_provider=bad)
        snap = col.snapshot()  # must not raise
        assert snap["runtime"]["lookahead"]["current_states"] is None
        assert snap["nodes"] == []

    def test_missing_env_attributes_are_soft(self):
        class Bare:  # no node_info, no mobility_storage_statistics, etc.
            pass
        col = make_col(env_provider=lambda: Bare())
        snap = col.snapshot()
        assert snap["runtime"]["lookahead"]["peak_states"] == 0
        assert snap["nodes"] == []

    def test_no_provider(self):
        col = make_col(env_provider=None)
        snap = col.snapshot()
        assert snap["runtime"]["lookahead"]["current_states"] is None


class TestCsiDims:
    """Realized CSI antenna dimensions fed by the router (wire-derived)."""

    def test_dims_absent_until_first_cfr(self):
        # No CFR observed yet -> no fabricated dimensions; UI renders "—".
        col = make_col()
        assert "csi_dims" not in col.snapshot()["config"]

    def test_dims_stored_and_exposed(self):
        col = make_col()
        col.note_csi_request(1, 0.05, csi_dims={"n_tx": 1, "n_rx": 1,
                                                "n_sc": 3072})
        assert col.snapshot()["config"]["csi_dims"] == {
            "n_tx": 1, "n_rx": 1, "n_sc": 3072}

    def test_dims_without_env_provider(self):
        # csi_dims is collector state, independent of the env live-pull.
        col = make_col(env_provider=None)
        col.note_csi_request(1, 0.05, csi_dims={"n_tx": 2, "n_rx": 2,
                                                "n_sc": 8})
        assert col.snapshot()["config"]["csi_dims"] == {
            "n_tx": 2, "n_rx": 2, "n_sc": 8}

    def test_dims_stores_a_copy(self):
        # Mutating the caller's dict afterwards must not corrupt the snapshot.
        col = make_col()
        d = {"n_tx": 2, "n_rx": 2, "n_sc": 8}
        col.note_csi_request(1, 0.05, csi_dims=d)
        d["n_tx"] = 99
        assert col.snapshot()["config"]["csi_dims"]["n_tx"] == 2

    def test_dims_none_keeps_previous(self):
        # A reply without a valid CFR (csi_dims=None) keeps the last dims.
        col = make_col()
        col.note_csi_request(1, 0.05, csi_dims={"n_tx": 1, "n_rx": 1,
                                                "n_sc": 4})
        col.note_csi_request(0, 0.05, csi_dims=None)   # error / no CFR path
        assert col.snapshot()["config"]["csi_dims"] == {
            "n_tx": 1, "n_rx": 1, "n_sc": 4}


class TestTrajectory:
    def _env_with_history(self, n_points=5):
        class ConstantMobility:  # class name decides the "ap" kind
            def __init__(self):
                self.pos = [1.0, 2.0, 3.0]
                self.velocity = [0.0, 0.0, 0.0]
                self.pos_history = {}
        class RandomWalkMobility:
            def __init__(self, n):
                self.pos = [0.5, 0.5, 1.6]
                self.velocity = [0.7, 0.1, 0.0]
                # out-of-order keys; values are 3-vectors
                self.pos_history = {t * 10: [float(t), float(t) * 2, 1.6]
                                    for t in reversed(range(n))}
        class TrajEnv:
            node_info = {0: ConstantMobility(), 1: RandomWalkMobility(n_points)}
        return TrajEnv()

    def test_kinds_and_trails(self):
        col = make_col(env_provider=lambda: self._env_with_history(5))
        traj = col.trajectory()
        assert traj["note"] is None
        by_id = {n["id"]: n for n in traj["nodes"]}
        assert by_id[0]["kind"] == "ap"          # ConstantMobility -> ap
        assert by_id[1]["kind"] == "sta"         # everything else -> sta
        assert by_id[1]["mobility"] == "RandomWalkMobility"
        # trail sorted by sim time, x == t, y == 2t
        trail = by_id[1]["trail"]
        assert trail == [[0.0, 0.0], [1.0, 2.0], [2.0, 4.0], [3.0, 6.0], [4.0, 8.0]]
        assert by_id[0]["trail"] == []           # empty history -> empty trail

    def test_static_sta_labelled_by_rx_id_not_mobility(self):
        # Munich-style demo: AP and STA are BOTH ConstantMobility. The old
        # "ConstantMobility => ap" heuristic labelled BOTH as APs (the user
        # saw two APs on the map). The downlink receiver id seen in
        # note_link_cfr must win: node 0 (a receiver) is a STA, node 1 (never
        # a receiver, i.e. the transmitter) is the AP.
        class ConstantMobility:
            def __init__(self, pos):
                self.pos = pos
                self.velocity = [0.0, 0.0, 0.0]
                self.pos_history = {}
        class TrajEnv:
            node_info = {0: ConstantMobility([45.0, 90.0, 1.5]),   # STA (street)
                         1: ConstantMobility([8.5, 21.0, 27.0])}   # AP (rooftop)
        col = make_col(env_provider=lambda: TrajEnv())
        col.note_link_cfr(rx_id=0, h=None, sim_time_ns=0)  # node 0 receives CFR
        by_id = {n["id"]: n for n in col.trajectory()["nodes"]}
        assert by_id[0]["kind"] == "sta"   # receiver => STA (not AP)
        assert by_id[1]["kind"] == "ap"    # never a receiver => AP

    def test_rx_id_recorded_even_if_metric_unresolved(self):
        # note_link_cfr marks the receiver as a STA up front, before the SNR
        # metric is resolvable (no sim_init yet) -- the map must not depend on
        # the metric succeeding.
        class ConstantMobility:
            def __init__(self):
                self.pos = [0.0, 0.0, 0.0]
                self.velocity = [0.0, 0.0, 0.0]
                self.pos_history = {}
        class TrajEnv:
            node_info = {0: ConstantMobility(), 1: ConstantMobility()}
        col = make_col(env_provider=lambda: TrajEnv())
        col.note_link_cfr(rx_id=1, h=None, sim_time_ns=0)  # metric unresolved
        by_id = {n["id"]: n for n in col.trajectory()["nodes"]}
        assert by_id[1]["kind"] == "sta"
        assert by_id[0]["kind"] == "ap"

    def test_uplink_does_not_mark_ap_as_sta(self):
        # 5-STA Munich demo regression: AP = node 5 (the sole ConstantMobility
        # node), STAs 0-4 use RandomWalkMobility. In P2MP mode every request
        # computes tx -> (all other nodes), so an uplink ACK (tx=STA) has the
        # AP among the receivers. The collector must drop that uplink sample
        # (tx_node given, tx != AP); otherwise the AP lands in _rx_ids and the
        # map renders it as "STA5" instead of the AP (the reported bug).
        class ConstantMobility:
            def __init__(self, pos):
                self.pos = pos
                self.velocity = [0.0, 0.0, 0.0]
                self.pos_history = {}
        class RandomWalkMobility:
            def __init__(self, pos):
                self.pos = pos
                self.velocity = [1.0, 0.0, 0.0]
                self.pos_history = {}
        class TrajEnv:
            node_info = {0: RandomWalkMobility([45.0, 90.0, 1.5]),
                         1: RandomWalkMobility([8.0, 38.0, 1.5]),
                         2: RandomWalkMobility([0.0, 134.0, 1.5]),
                         3: RandomWalkMobility([103.0, 96.0, 1.5]),
                         4: RandomWalkMobility([-13.0, 84.0, 1.5]),
                         5: ConstantMobility([8.5, 21.0, 27.0])}  # AP (rooftop)
        col = make_col(env_provider=lambda: TrajEnv())
        # Downlink burst: AP(5) transmits, P2MP reaches every STA (0-4).
        for rx in (0, 1, 2, 3, 4):
            col.note_link_cfr(rx_id=rx, h=None, sim_time_ns=0, tx_node=5)
        # Uplink ACK from STA0(0): P2MP reaches the other STAs AND the AP(5).
        for rx in (1, 2, 3, 4, 5):
            col.note_link_cfr(rx_id=rx, h=None, sim_time_ns=0, tx_node=0)
        by_id = {n["id"]: n for n in col.trajectory()["nodes"]}
        assert by_id[5]["kind"] == "ap", "AP must stay AP after an uplink ACK"
        for sta in (0, 1, 2, 3, 4):
            assert by_id[sta]["kind"] == "sta", f"node {sta} must be a STA"

    def test_legacy_rx_only_still_marks_sta(self):
        # Backwards compatibility: an unpatched server (no tx_node) keeps the
        # legacy behaviour -- every receiver is treated as a STA. This is what
        # the existing role tests rely on.
        class ConstantMobility:
            def __init__(self, pos):
                self.pos = pos
                self.velocity = [0.0, 0.0, 0.0]
                self.pos_history = {}
        class TrajEnv:
            node_info = {0: ConstantMobility([45.0, 90.0, 1.5]),
                         1: ConstantMobility([8.5, 21.0, 27.0])}
        col = make_col(env_provider=lambda: TrajEnv())
        col.note_link_cfr(rx_id=0, h=None, sim_time_ns=0)  # tx_node omitted
        by_id = {n["id"]: n for n in col.trajectory()["nodes"]}
        assert by_id[0]["kind"] == "sta"
        assert by_id[1]["kind"] == "ap"

    def test_downsample_keeps_bounds(self):
        col = make_col(env_provider=lambda: self._env_with_history(700))
        traj = col.trajectory(max_points=300)
        trail = [n for n in traj["nodes"] if n["id"] == 1][0]["trail"]
        assert len(trail) <= 300
        assert trail[0] == [0.0, 0.0]        # oldest kept
        assert trail[-1] == [699.0, 1398.0]  # newest kept

    def test_no_env_is_soft(self):
        col = make_col(env_provider=None)
        traj = col.trajectory()
        assert traj["nodes"] == []
        assert traj["sim_time_ns"] is None
        assert traj["note"] is not None

    def test_provider_failure_is_soft(self):
        def bad():
            raise RuntimeError("boom")
        col = make_col(env_provider=bad)
        traj = col.trajectory()
        assert traj["nodes"] == []
        assert traj["note"] is not None

    def test_sim_time_from_config(self):
        col = make_col(env_provider=lambda: self._env_with_history(2))
        col.note_init({"scene_file": "x.xml"})
        col.note_csi_request(num_links=1, latency_s=0.1, sim_time_ns=7_000_000_000)
        assert col.trajectory()["sim_time_ns"] == 7_000_000_000


class TestHostStats:
    def test_set_gpu_and_cpu_reach_snapshot(self):
        col = make_col()
        col.set_gpu({"index": 0, "name": "H100", "util_pct": 42.0,
                     "mem_used_mib": 1.0, "mem_total_mib": 2.0, "temp_c": 33.0})
        col.set_cpu({"util_pct": 12.5, "cores": 64,
                     "load_1m": 1.5, "load_5m": 1.4, "load_15m": 1.3})
        r = col.snapshot()["runtime"]
        assert r["gpu"]["name"] == "H100"
        assert r["cpu"]["util_pct"] == pytest.approx(12.5)
        assert r["cpu"]["cores"] == 64
        # snapshot copies: mutating the source dict must not leak in
        col.set_cpu(None)
        assert col.snapshot()["runtime"]["cpu"] is None

    def test_set_cpu_none_is_soft(self):
        col = make_col()
        col.set_cpu(None)
        assert col.snapshot()["runtime"]["cpu"] is None


class TestConfigSnapshot:
    def test_returns_copy(self):
        col = make_col()
        col.note_init({"scene_file": "a.xml"})
        snap = col.config_snapshot()
        snap["scene_file"] = "b.xml"
        assert col.config_snapshot()["scene_file"] == "a.xml"


class TestThreadSafety:
    def test_concurrent_push_and_snapshot(self):
        col = make_col(env_provider=lambda: FakeEnv())
        stop = threading.Event()
        errors = []

        def pusher():
            try:
                i = 0
                while not stop.is_set():
                    col.note_csi_request(num_links=1, latency_s=0.001 * (i % 7))
                    i += 1
            except Exception as exc:  # pragma: no cover
                errors.append(exc)

        def puller():
            try:
                while not stop.is_set():
                    snap = col.snapshot()
                    assert "runtime" in snap
            except Exception as exc:  # pragma: no cover
                errors.append(exc)

        threads = [threading.Thread(target=pusher) for _ in range(3)]
        threads += [threading.Thread(target=puller) for _ in range(2)]
        for t in threads:
            t.start()
        time.sleep(0.3)
        stop.set()
        for t in threads:
            t.join(timeout=5)
        assert errors == []
        r = col.snapshot()["runtime"]
        assert r["csi_requests_total"] > 0
        # rate history always has the fixed bucket count
        assert len(r["rate_history"]) == HISTORY_BUCKETS

class TestSnrMetricFeed:
    """MI-based effective-SNR feed (server-side metric)."""

    YAML = """scenario: test
phy:
  noise_figure_db:      {value: 9,  unit: dB, source: "test"}
  ap_tx_power_dbm:      {value: 23, unit: dBm, source: "test"}
"""

    def test_waiting_note_before_init(self):
        col = make_col()
        col.note_link_cfr(1, np.ones((1, 1, 4), complex), 1000)
        snap = col.snr_metric_snapshot()
        assert snap["links"] == {}
        assert snap["note"] is not None and "waiting" in snap["note"]

    def test_records_series_and_params(self, tmp_path):
        p = tmp_path / "s1.yaml"
        p.write_text(self.YAML)
        col = make_col(scenario_yaml=str(p))
        col.note_init({"subcarrier_spacing_hz": 78125.0})
        h = np.ones((1, 2, 8), complex)
        col.note_link_cfr(3, h, 5_000_000_000)
        col.note_link_cfr(3, h * 2.0, 6_000_000_000)
        col.note_link_cfr(4, h, 6_000_000_000)
        snap = col.snr_metric_snapshot()
        assert snap["params"]["noise_figure_db"] == 9.0
        assert snap["params"]["tx_power_dbm"] == 23.0
        assert snap["params"]["subcarrier_spacing_hz"] == 78125.0
        assert set(snap["links"]) == {"3", "4"}
        link3 = snap["links"]["3"]
        assert link3["n_samples"] == 2
        assert link3["latest_sim_time_ns"] == 6_000_000_000
        assert link3["latest_snr_db"] is not None
        assert [pt[0] for pt in link3["series"]] == [5.0, 6.0]
        # stronger channel (|h|^2 x4) must yield the higher effective SNR
        assert link3["latest_snr_db"] > snap["links"]["4"]["latest_snr_db"]

    def test_wb_loss_series_recorded(self, tmp_path):
        """The TX-power-independent channel-loss series the panel plots."""
        p = tmp_path / "s1.yaml"
        p.write_text(self.YAML)
        col = make_col(scenario_yaml=str(p))
        col.note_init({"subcarrier_spacing_hz": 78125.0})
        # wb_loss_db = -10*log10(mean|h|^2); |ones|^2 -> 1 -> 0 dB,
        # |2*ones|^2 -> 4 -> -6.0206 dB.
        col.note_link_cfr(3, np.ones((1, 2, 8), complex), 5_000_000_000)
        col.note_link_cfr(3, np.ones((1, 2, 8), complex) * 2.0, 6_000_000_000)
        col.note_link_cfr(4, np.ones((1, 2, 8), complex), 6_000_000_000)
        snap = col.snr_metric_snapshot()
        link3 = snap["links"]["3"]
        assert "wb_loss_series" in link3
        wbs = link3["wb_loss_series"]
        # same (t_s, value, mi) tuple layout as the SNR series; series values are
        # rounded to 3 decimals by _downsample_snr, so allow 1e-3 there.
        assert [pt[0] for pt in wbs] == [5.0, 6.0]
        assert wbs[0][1] == pytest.approx(0.0, abs=1e-3)
        assert wbs[1][1] == pytest.approx(-10.0 * np.log10(4.0), abs=1e-3)
        # latest_wb_loss_db is the full-precision metric result (unrounded)
        assert link3["latest_wb_loss_db"] == pytest.approx(-10.0 * np.log10(4.0), abs=1e-6)
        # a second link with |h|^2 == 1 gets its own wb_loss series (0 dB loss)
        link4 = snap["links"]["4"]
        assert [pt[0] for pt in link4["wb_loss_series"]] == [6.0]
        assert link4["latest_wb_loss_db"] == pytest.approx(0.0, abs=1e-6)

    def test_wb_loss_recorded_when_snr_metric_unavailable(self, tmp_path, monkeypatch):
        """A link still appears (with wb_loss only) if the SNR metric fails."""
        import dashboard.collector as coll
        p = tmp_path / "s1.yaml"
        p.write_text(self.YAML)
        col = make_col(scenario_yaml=str(p))
        col.note_init({"subcarrier_spacing_hz": 78125.0})

        def fake_metric(h, df_hz, tx_dbm, nf_db):
            return {"wb_loss_db": 84.8, "snr_eff_db": None,
                    "mi_bps_hz": None, "note": None}

        monkeypatch.setattr(coll, "su_mimo_effective_snr_db", fake_metric)
        col.note_link_cfr(7, np.ones((1, 2, 8), complex), 1_000_000_000)
        snap = col.snr_metric_snapshot()
        assert set(snap["links"]) == {"7"}
        link7 = snap["links"]["7"]
        assert link7["series"] == []            # no SNR samples
        assert link7["latest_snr_db"] is None
        assert link7["latest_wb_loss_db"] == pytest.approx(84.8)
        assert [pt[0] for pt in link7["wb_loss_series"]] == [1.0]
        assert link7["wb_loss_series"][0][1] == pytest.approx(84.8)

    def test_yaml_fallback_defaults(self):
        col = make_col(scenario_yaml=None)
        col.note_init({"subcarrier_spacing_hz": 30000.0})
        col.note_link_cfr(0, np.ones((1, 1, 4), complex), 1)
        snap = col.snr_metric_snapshot()
        assert snap["params"]["noise_figure_db"] == 7.0
        assert snap["params"]["tx_power_dbm"] == 20.0
        assert snap["note"] is not None and "fallback" in snap["note"]

    def test_bad_cfr_sets_note_and_no_samples(self):
        col = make_col()
        col.note_init({"subcarrier_spacing_hz": 78125.0})
        col.note_link_cfr(1, np.zeros((2, 2), dtype=complex), 1)  # wrong ndim
        col.note_link_cfr(1, "not an array", 2)                   # garbage
        snap = col.snr_metric_snapshot()
        # contract: a link only appears once it has >= 1 successful sample
        assert snap["links"] == {}
        assert snap["note"] is not None

    def test_snapshot_carries_section(self):
        snap = make_col().snapshot()
        sm = snap["snr_metric"]
        assert set(sm.keys()) == {"params", "links", "note"}
        assert sm["params"] is None and sm["links"] == {}

    def test_series_downsample_keeps_bounds(self):
        from dashboard.collector import _downsample_snr
        pts = [(i * 10_000_000, 30.0 + i, 5.0) for i in range(700)]  # 10 ms steps
        s = _downsample_snr(pts, 300)
        assert len(s) <= 300
        assert s[0][0] == 0.0 and s[-1][0] == 6.99
