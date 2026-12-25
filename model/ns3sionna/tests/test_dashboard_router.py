"""Unit tests for dashboard.router.RouterDashboard (stdlib + numpy only).

The router adapter derives every metric from the ZeroMQ protobuf messages that
flow through ns3sionna_router.py. These tests use lightweight stub messages
with the same attribute surface (including proto3 HasField semantics) so the
suite stays independent of the ns3sionna checkout and the Sionna stack.
"""
import math
import threading
import time
import urllib.request

import numpy as np
import pytest

from dashboard.router import (_REPORTED_RT_MOBILITY_ATTRS,
                                   ConstantMobility, RandomWalkMobility,
                                   RouterDashboard, TRAIL_HISTORY_MAX,
                                   _cfr_matrix, _zmq_bind_port)


# ---------------------------------------------------------------- stub messages

class StubVector:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)


class _HasFieldMixin:
    """proto3-like HasField: only fields present in _set count as set."""

    def HasField(self, name):
        return name in getattr(self, "_set", ())


class StubTxNode(_HasFieldMixin):
    def __init__(self, node_id, pos=None):
        self.id = node_id
        self.position = pos if pos is not None else StubVector()
        self._set = ("position",) if pos is not None else ()


class StubRxNode(_HasFieldMixin):
    def __init__(self, node_id, pos=None, wb_loss=0.0, frequencies=None,
                 csi_real=None, csi_imag=None, num_rx_antennas=0,
                 num_tx_antennas=0):
        self.id = node_id
        self.position = pos if pos is not None else StubVector()
        self._set = ("position",) if pos is not None else ()
        self.wb_loss = wb_loss
        self.frequencies = frequencies or []
        self.csi_real = csi_real or []
        self.csi_imag = csi_imag or []
        self.num_rx_antennas = num_rx_antennas
        self.num_tx_antennas = num_tx_antennas


class StubChannelState(_HasFieldMixin):
    def __init__(self, start_time=0, end_time=0, tx_node=None, rx_nodes=None):
        self.start_time = start_time
        self.end_time = end_time
        self.tx_node = tx_node if tx_node is not None else StubTxNode(0)
        self._set = ("tx_node",) if tx_node is not None else ()
        self.rx_nodes = rx_nodes or []


class StubResponse:
    def __init__(self, csi=None):
        from types import SimpleNamespace
        self.channel_state_response = SimpleNamespace(csi=csi or [])


class StubRequest:
    def __init__(self, tx_node=0, time=0):
        self.tx_node = tx_node
        self.time = time


class StubNode:
    """SimInitMessage.NodeInfo stand-in (oneof model)."""

    def __init__(self, node_id, kind="constant_position_model", pos=(0.0, 0.0, 0.0)):
        self.id = node_id
        self._kind = kind
        setattr(self, kind, StubModel(pos))

    def WhichOneof(self, name):
        return self._kind


class StubModel:
    def __init__(self, pos):
        self.position = StubVector(*pos)


class StubInit(_HasFieldMixin):
    def __init__(self, nodes=None, **overrides):
        fields = dict(scene_fname="munich-outdoor.xml", seed=42, frequency=5950,
                      channel_bw=20, fft_size=256, subcarrier_spacing=78125,
                      mode=3, sub_mode=-1, fixed_coherence_time_ms=0,
                      time_evo_model="position")
        fields.update(overrides)
        for key, value in fields.items():
            setattr(self, key, value)
        self.nodes = nodes if nodes is not None else []
        # proto3 message fields are only "set" when explicitly provided.
        self._set = tuple(k for k in ("randomness", "tx_array", "rx_array")
                          if k in fields)


class StubArray:
    """SimInitMessage.AntennaArrayConfig stand-in."""

    def __init__(self, num_rows=2, num_cols=2, vertical_spacing=0.5,
                 horizontal_spacing=0.5, pattern="tri", polarization="+-45"):
        self.num_rows = num_rows
        self.num_cols = num_cols
        self.vertical_spacing = vertical_spacing
        self.horizontal_spacing = horizontal_spacing
        self.pattern = pattern
        self.polarization = polarization


class StubRandomness:
    """SimInitMessage.Randomness stand-in (explicit stream IDs)."""

    def __init__(self, mapping_version=1, ns3_seed=42, ns3_run=0,
                 rt_stream=7, mobility_stream=13):
        self.mapping_version = mapping_version
        self.ns3_seed = ns3_seed
        self.ns3_run = ns3_run
        self.rt_stream = rt_stream
        self.mobility_stream = mobility_stream


class FakeEnv:
    """Minimal env stand-in; prepare() attaches _dashboard like the router."""


def munich_init():
    """Munich demo topology: STA 0 random walk, AP 1 constant (node ids as
    in example-munich-mobility-sionna.cc: STA created first -> id 0)."""
    return StubInit(nodes=[
        StubNode(0, "random_walk_model", pos=(25.0, 30.0, 1.5)),
        StubNode(1, "constant_position_model", pos=(8.5, 21.0, 27.0)),
    ])


def make_dashboard(**kw):
    return RouterDashboard(zmq_bind="tcp://127.0.0.1:5555",
                           start_pollers=False, **kw)


def wire_cfr(h, wb_loss_db=0.0, n_rx=None, n_tx=None):
    """Serialize [n_rx, n_tx, n_sc] CFR exactly like mimo_data_contract
    (transpose to [sc, rx, tx], C-order flat) into a StubRxNode."""
    h = np.asarray(h, dtype=complex)
    n_rx = h.shape[0] if n_rx is None else n_rx
    n_tx = h.shape[1] if n_tx is None else n_tx
    flat = np.transpose(h, (2, 0, 1)).reshape(-1)
    n_sc = h.shape[2]
    return StubRxNode(node_id=0, pos=StubVector(25.0, 30.0, 1.5),
                      wb_loss=wb_loss_db, frequencies=list(range(n_sc)),
                      csi_real=[float(v) for v in flat.real],
                      csi_imag=[float(v) for v in flat.imag],
                      num_rx_antennas=n_rx, num_tx_antennas=n_tx)


# ------------------------------------------------------------------- helpers

def test_zmq_bind_port():
    assert _zmq_bind_port("tcp://127.0.0.1:5555") == 5555
    assert _zmq_bind_port("tcp://*:0") == 0
    assert _zmq_bind_port("") == 0
    assert _zmq_bind_port("garbage") == 0


# ------------------------------------------------------------- cfr math

class TestCfrMatrix:
    def test_roundtrip_wire_order(self):
        rng = np.random.default_rng(7)
        h_raw = (rng.standard_normal((2, 3, 4)) + 1j * rng.standard_normal((2, 3, 4)))
        rx = wire_cfr(h_raw, wb_loss_db=0.0)
        h = _cfr_matrix(rx)
        assert h.shape == (2, 3, 4)
        assert np.allclose(h, h_raw)

    def test_wb_loss_rescale(self):
        h_unit = np.ones((1, 1, 4), dtype=complex)  # mean|h|^2 = 1
        wb_db = 6.0206  # 10*log10(4)
        rx = wire_cfr(h_unit, wb_loss_db=wb_db)
        h = _cfr_matrix(rx)
        # rescaled mean power = 10^(-wb/10) -> wb_loss_db recomputes to wb_db
        wb_recomputed = -10.0 * math.log10(float(np.mean(np.abs(h) ** 2)))
        assert wb_recomputed == pytest.approx(wb_db, abs=1e-3)

    def test_legacy_defaults_single_antenna(self):
        rx = StubRxNode(node_id=0, frequencies=[0, 1], csi_real=[1.0, 0.0],
                        csi_imag=[0.0, 1.0])  # num_*_antennas = 0 -> 1
        h = _cfr_matrix(rx)
        assert h.shape == (1, 1, 2)
        assert np.allclose(h, [1.0, 1j])

    def test_empty_or_inconsistent_returns_none(self):
        assert _cfr_matrix(StubRxNode(node_id=0)) is None
        bad = StubRxNode(node_id=0, frequencies=[0, 1], csi_real=[1.0],
                         csi_imag=[0.0])
        assert _cfr_matrix(bad) is None


# ------------------------------------------------------------- lifecycle

class TestLifecycle:
    def test_prepare_attaches_handle_and_returns_per_session_collector(self):
        dash = make_dashboard()
        env = FakeEnv()
        collector = dash.prepare(env)
        assert collector is not None              # a fresh per-session collector
        handle = getattr(env, "_dashboard", None)
        assert handle is not None
        assert callable(handle.note_cfr)
        assert handle.collector is collector      # parked on the handle until opened
        # No session is open yet, so the default-session collector is None.
        assert dash.collector is None
        # A second env gets its OWN distinct collector (no global sharing).
        env2 = FakeEnv()
        collector2 = dash.prepare(env2)
        assert collector2 is not None and collector2 is not collector

    def test_opened_builds_view_and_config(self):
        dash = make_dashboard()
        env = FakeEnv()
        dash.prepare(env)
        init = munich_init()
        dash.opened(1, init, env, dash.collector)

        view = dash._env_provider()
        assert view is not None
        assert view.mode == 3 and view.sub_mode == -1
        assert isinstance(view.node_info[1], ConstantMobility)
        assert isinstance(view.node_info[0], RandomWalkMobility)
        assert view.node_info[1].pos == [8.5, 21.0, 27.0]
        assert view.node_info[0].pos == [25.0, 30.0, 1.5]

        cfg = dash.collector.config_snapshot()
        assert cfg["mode"] == 3
        assert cfg["scene_file"] == "munich-outdoor.xml"
        assert cfg["subcarrier_spacing_hz"] == 78125
        assert cfg["num_nodes"] == 2
        assert cfg["source"] == "router"
        snap = dash.collector.snapshot()
        assert snap["server"]["state"] == "initialized"
        assert snap["server"]["zmq_port"] == 5555

    def test_closed_keeps_last_view_for_review(self):
        dash = make_dashboard()
        env = FakeEnv()
        dash.prepare(env)
        dash.opened(1, munich_init(), env, dash.collector)
        assert dash._env_provider() is not None
        dash.closed(1)
        assert dash.collector.snapshot()["server"]["state"] == "closing"
        assert env._dashboard._state is None  # handle detached on close
        # The final view is retained so the map/trail keep showing the
        # completed run after the session closed (demo review convention).
        view = dash._env_provider()
        assert view is not None
        assert view.node_info[0].pos == [25.0, 30.0, 1.5]
        traj = dash.collector.trajectory()
        assert len(traj["nodes"]) == 2

    def test_closed_retention_replaced_by_next_session(self):
        dash = make_dashboard()
        env = FakeEnv()
        dash.prepare(env)
        dash.opened(1, munich_init(), env, dash.collector)
        dash.closed(1)
        assert dash._env_provider() is not None
        # A new session supersedes the retained view.
        env2 = FakeEnv()
        dash.prepare(env2)
        dash.opened(2, munich_init(), env2, dash.collector)
        assert dash._env_provider() is dash._sessions[2].view
        dash.closed(2)
        # Session 2 is popped from _sessions but retained as _last_state.
        assert dash._sessions.get(2) is None
        assert dash._last_state is not None
        assert dash._env_provider() is dash._last_state.view

    def test_never_opened_env_provider_is_none(self):
        dash = make_dashboard()
        assert dash._env_provider() is None
        dash.closed(1)  # closing an unknown session must not crash
        assert dash._env_provider() is None

    def test_opened_is_fail_soft_on_bad_init(self):
        dash = make_dashboard()
        env = FakeEnv()
        dash.prepare(env)

        class Broken:
            mode = None
            sub_mode = None
            nodes = None  # not iterable -> opened() must not raise

        dash.opened(1, Broken(), env, dash.collector)  # no exception
        assert dash._env_provider() is None


# ------------------------------------------------------------- init config

class TestInitConfig:
    """_init_config maps only wire/CLI-known fields (design rule, owner)."""

    def test_maps_wire_fields_with_legacy_seed_fallback(self):
        dash = make_dashboard()
        cfg = dash._init_config(munich_init())
        # channel_bw on the wire -> bandwidth_mhz (was a key mismatch: router
        # emitted channel_bw_mhz while the UI read bandwidth_mhz -> "—").
        assert cfg["bandwidth_mhz"] == 20
        assert cfg["seed"] == 42
        # No randomness on the wire -> legacy seed-only fallback, rt unknown.
        assert cfg["seeds"] == {"mobility": 42, "rt": None}
        # Arrays omitted on the wire -> honest None (UI shows "—"), no default.
        assert cfg["tx_array"] is None
        assert cfg["rx_array"] is None

    def test_maps_randomness_streams_and_arrays(self):
        dash = make_dashboard()
        init = StubInit(
            nodes=[StubNode(0, "constant_position_model")],
            randomness=StubRandomness(rt_stream=7, mobility_stream=13),
            tx_array=StubArray(num_rows=4, num_cols=4),
            rx_array=StubArray(num_rows=1, num_cols=1))
        cfg = dash._init_config(init)
        assert cfg["seeds"] == {"mobility": 13, "rt": 7}
        assert cfg["tx_array"]["num_rows"] == 4 and cfg["tx_array"]["num_cols"] == 4
        assert cfg["tx_array"]["polarization"] == "+-45"
        assert cfg["rx_array"]["num_rows"] == 1

    def test_no_rt_block_seeded_so_live_pull_can_fill_it(self):
        # Regression guard: note_init must NOT seed config["rt"], or the
        # collector's live-pull config.setdefault("rt", ...) would become a
        # no-op and the worker-reported backend / CLI rt_fast would never
        # reach the snapshot. The rt bundle is built entirely from the view.
        for kw in ({"rt_mode_control": False, "rt_fast": True},
                   {"rt_mode_control": True}):
            dash = make_dashboard(**kw)
            assert "rt" not in dash._init_config(munich_init())


class TestWorkerBackend:
    """The isolated worker reports its measured RT backend at startup."""

    def test_opened_surfaces_worker_backend_into_snapshot(self):
        class WorkerEnv(FakeEnv):
            backend = {"rt_backend": "cuda_ad_mono_polarized", "uses_gpu": True}

        dash = make_dashboard()
        env = WorkerEnv()
        dash.prepare(env)
        dash.opened(1, munich_init(), env, dash.collector)
        view = dash._env_provider()
        assert view.rt_backend == "cuda_ad_mono_polarized"
        assert view.uses_gpu is True
        # Regression: the live pull must merge the worker-reported backend
        # into the config snapshot (a pre-seeded config["rt"] would block the
        # setdefault and hide it).
        rt = dash.collector.snapshot()["config"]["rt"]
        assert rt["backend"] == "cuda_ad_mono_polarized"
        assert rt["uses_gpu"] is True

    def test_rt_fast_surfaced_on_view_only_for_isolated(self):
        # The worker does NOT report rt_fast (it reports the rt_mode it derives
        # from it), so for isolated sessions — where the env reports a worker
        # backend/config bundle — the CLI --rt-fast is the only honest source
        # and is surfaced on the view (the live pull reports it as rt.fast;
        # design rule allows CLI args). Decoupled from rt_mode_control:
        # isolated sessions now have runtime control too, but rt_fast stays a
        # CLI-only field, so the gate is the worker bundle, not the flag.
        class WorkerEnv(FakeEnv):
            backend = {"rt_backend": "cuda_ad_mono_polarized", "uses_gpu": True,
                       "config": {"rt_mode": 1}}

        iso = make_dashboard(rt_mode_control=True, rt_fast=True)
        env = WorkerEnv()
        iso.prepare(env)
        iso.opened(1, munich_init(), env, iso.collector)
        assert iso._env_provider().rt_fast is True
        assert iso.collector.snapshot()["config"]["rt"]["fast"] is True
        # In-process (no worker backend bundle): the real env would carry its
        # own rt_fast; the router must not shadow it, so the view keeps
        # rt_fast=None.
        inp = make_dashboard(rt_mode_control=True, rt_fast=True)
        env2 = FakeEnv()  # no .backend -> not isolated
        inp.prepare(env2)
        inp.opened(1, munich_init(), env2, inp.collector)
        assert inp._env_provider().rt_fast is None

    def test_opened_without_backend_report_leaves_none(self):
        dash = make_dashboard()
        env = FakeEnv()  # no .backend (in-process or worker not yet started)
        dash.prepare(env)
        dash.opened(1, munich_init(), env, dash.collector)
        view = dash._env_provider()
        assert view.rt_backend is None
        assert view.uses_gpu is None
        # Static RT/mobility attrs stay None too -> the UI renders "—".
        for attr in _REPORTED_RT_MOBILITY_ATTRS:
            assert getattr(view, attr) is None

    def test_opened_surfaces_worker_config_bundle(self):
        # The worker's startup report carries the RT/mobility config (set in
        # SionnaEnv.__init__; in the phase-2 build it never changes during a
        # run, so the one-shot handshake carries it). opened() surfaces it on
        # the view so the collector reads measured values instead of "—".
        # Reported False must stay False (not become None). rt_mode is the
        # INITIAL bundle; the phase-3 status channel will report the ACTIVE one.
        class WorkerEnv(FakeEnv):
            backend = {
                "rt_backend": "cuda_ad_mono_polarized",
                "uses_gpu": True,
                "config": {
                    "rt_mode": 1,
                    "rt_max_depth": 3,
                    "rt_samples_per_src": 10 ** 6,
                    "rt_max_parallel_links": 256,
                    "rt_los": True,
                    "rt_diffuse_reflection": False,   # rt_fast -> honestly False
                    "mobility_bbox_enabled": False,
                    "mobility_bbox_margin": 1.0,
                    "mobility_history_limit": 1024,
                    "equidistant_walk_steps": 0,
                },
            }

        dash = make_dashboard()
        env = WorkerEnv()
        dash.prepare(env)
        dash.opened(1, munich_init(), env, dash.collector)
        view = dash._env_provider()
        assert view.rt_mode == 1
        assert view.rt_max_depth == 3
        assert view.rt_samples_per_src == 10 ** 6
        assert view.rt_max_parallel_links == 256
        assert view.rt_los is True
        assert view.rt_diffuse_reflection is False   # reported False stays False
        assert view.mobility_bbox_enabled is False
        assert view.mobility_bbox_margin == 1.0
        assert view.mobility_history_limit == 1024
        assert view.equidistant_walk_steps == 0
        # Unreported attrs stay None -> "—" (no fabrication).
        assert view.rt_max_num_paths_per_src is None
        # The collector's live pull merges them into the config snapshot.
        cfg = dash.collector.snapshot()["config"]
        assert cfg["rt"]["rt_mode"] == 1
        assert cfg["rt"]["max_depth"] == 3
        assert cfg["rt"]["samples_per_src"] == 10 ** 6
        assert cfg["rt"]["max_parallel_links"] == 256
        assert cfg["rt"]["los"] is True
        assert cfg["rt"]["diffuse_reflection"] is False
        assert cfg["mobility"]["history_limit"] == 1024
        assert cfg["mobility"]["bbox_enabled"] is False
        assert cfg["mobility"]["bbox_margin_m"] == 1.0


# ------------------------------------------------------------- note_cfr

class TestNoteCfr:
    def _opened(self):
        dash = make_dashboard()
        env = FakeEnv()
        dash.prepare(env)
        dash.opened(1, munich_init(), env, dash.collector)
        return dash, env

    def test_downlink_records_position_trail_and_metric(self):
        dash, env = self._opened()
        handle = env._dashboard
        h = np.ones((1, 1, 4), dtype=complex)
        rx = wire_cfr(h, wb_loss_db=6.0206)
        rx.id = 0
        st = StubChannelState(start_time=1_000_000_000,
                              tx_node=StubTxNode(1, StubVector(8.5, 21.0, 27.0)),
                              rx_nodes=[rx])
        handle.note_cfr(StubRequest(tx_node=1, time=1_000_000_000),
                        StubResponse(csi=[st]), 0.068)

        snap = dash.collector.snapshot()
        assert snap["runtime"]["csi_requests_total"] == 1
        assert snap["runtime"]["links_total"] == 1
        links = snap["snr_metric"]["links"]
        assert "0" in links
        assert links["0"]["n_samples"] == 1
        assert links["0"]["latest_wb_loss_db"] == pytest.approx(6.0206, abs=0.01)
        assert links["0"]["series"][0][0] == pytest.approx(1.0, abs=1e-6)

        traj = dash.collector.trajectory()
        nodes = {n["id"]: n for n in traj["nodes"]}
        assert nodes[0]["pos"] == [25.0, 30.0, 1.5]
        assert nodes[0]["trail"] == [[25.0, 30.0]]
        assert nodes[0]["kind"] == "sta"   # seen as downlink receiver
        assert nodes[1]["kind"] == "ap"    # constant, never a receiver
        assert nodes[1]["pos"] == [8.5, 21.0, 27.0]

    def test_csi_dims_captured_from_first_valid_cfr(self):
        # Realized antenna dimensions (wire-derived via _cfr_matrix) surface
        # in config.csi_dims. SISO reply -> 1 tx x 1 rx x 4 subcarriers.
        dash, env = self._opened()
        handle = env._dashboard
        h = np.ones((1, 1, 4), dtype=complex)
        rx = wire_cfr(h, wb_loss_db=6.0)
        rx.id = 0
        st = StubChannelState(start_time=1_000_000_000,
                              tx_node=StubTxNode(1, StubVector(8.5, 21.0, 27.0)),
                              rx_nodes=[rx])
        handle.note_cfr(StubRequest(tx_node=1, time=1_000_000_000),
                        StubResponse(csi=[st]), 0.068)
        dims = dash.collector.snapshot()["config"].get("csi_dims")
        assert dims == {"n_tx": 1, "n_rx": 1, "n_sc": 4}

    def test_csi_dims_mimo_reports_realized_dimensions(self):
        # A 2x2 MIMO CFR reports its realized dimensions, not 1x1.
        dash, env = self._opened()
        handle = env._dashboard
        h = np.ones((2, 2, 8), dtype=complex)
        rx = wire_cfr(h, wb_loss_db=6.0)
        rx.id = 0
        st = StubChannelState(start_time=1_000_000_000,
                              tx_node=StubTxNode(1, StubVector(8.5, 21.0, 27.0)),
                              rx_nodes=[rx])
        handle.note_cfr(StubRequest(tx_node=1, time=1_000_000_000),
                        StubResponse(csi=[st]), 0.068)
        dims = dash.collector.snapshot()["config"].get("csi_dims")
        assert dims == {"n_tx": 2, "n_rx": 2, "n_sc": 8}

    def test_csi_dims_absent_before_first_cfr(self):
        # No CFR yet -> no fabricated dimensions; the UI renders "—".
        dash, env = self._opened()
        assert "csi_dims" not in dash.collector.snapshot()["config"]

    def test_velocity_from_two_samples(self):
        dash, env = self._opened()
        handle = env._dashboard
        h = np.ones((1, 1, 2), dtype=complex)
        for t_ns, x in ((0, 25.0), (1_000_000_000, 27.0)):
            rx = wire_cfr(h, wb_loss_db=0.0)
            rx.position = StubVector(x, 30.0, 1.5)
            st = StubChannelState(start_time=t_ns,
                                  tx_node=StubTxNode(1, StubVector(8.5, 21.0, 27.0)),
                                  rx_nodes=[rx])
            handle.note_cfr(StubRequest(tx_node=1, time=t_ns),
                            StubResponse(csi=[st]), 0.05)
        traj = dash.collector.trajectory()
        sta = [n for n in traj["nodes"] if n["id"] == 0][0]
        assert sta["velocity"][0] == pytest.approx(2.0, abs=1e-9)  # 2 m in 1 s
        assert len(sta["trail"]) == 2

    def test_lah_records_first_state_position_only(self):
        # Realistic SISO mode-3 LAH reply: one ChannelState per look-ahead step,
        # states[0] at the requested (current) time, the rest Tc-spaced into the
        # future with predicted (moved) positions. The marker and trail must show
        # the current position; all states still feed the CFR/wb_loss series.
        dash, env = self._opened()
        handle = env._dashboard
        h = np.ones((1, 1, 2), dtype=complex)
        tc_ns = 3_900_000
        states = []
        for i, (x, loss) in enumerate(((25.0, 60.0), (26.0, 61.0),
                                       (27.0, 62.0), (28.0, 63.0))):
            rx = wire_cfr(h, wb_loss_db=loss)
            rx.position = StubVector(x, 30.0, 1.5)   # predicted future position
            states.append(StubChannelState(
                start_time=i * tc_ns,
                tx_node=StubTxNode(1, StubVector(8.5, 21.0, 27.0)),
                rx_nodes=[rx]))
        handle.note_cfr(StubRequest(tx_node=1, time=0),
                        StubResponse(csi=states), 0.05)

        traj = dash.collector.trajectory()
        sta = [n for n in traj["nodes"] if n["id"] == 0][0]
        assert sta["pos"] == [25.0, 30.0, 1.5]    # first state, not the future
        assert sta["trail"] == [[25.0, 30.0]]     # no predicted points in trail

        snap = dash.collector.snapshot()
        links = snap["snr_metric"]["links"]
        assert links["0"]["n_samples"] == 4       # all 4 states feed the series
        assert links["0"]["latest_wb_loss_db"] == pytest.approx(63.0, abs=0.01)
        assert len(links["0"]["series"]) == 4

    def test_uplink_sample_dropped(self):
        dash, env = self._opened()
        handle = env._dashboard
        h = np.ones((1, 1, 2), dtype=complex)
        rx = wire_cfr(h, wb_loss_db=0.0)   # rx = AP (id 1), tx = STA (id 0)
        rx.id = 1
        st = StubChannelState(start_time=0,
                              tx_node=StubTxNode(0, StubVector(25.0, 30.0, 1.5)),
                              rx_nodes=[rx])
        handle.note_cfr(StubRequest(tx_node=0, time=0), StubResponse(csi=[st]), 0.05)
        snap = dash.collector.snapshot()
        # uplink (tx != AP): no receiver role, no metric sample
        assert snap["snr_metric"]["links"] == {}
        traj = dash.collector.trajectory()
        assert [n for n in traj["nodes"] if n["id"] == 1][0]["kind"] == "ap"

    def test_missing_cfr_still_counts_request(self):
        dash, env = self._opened()
        handle = env._dashboard
        rx = StubRxNode(node_id=0)  # no frequencies -> _cfr_matrix None
        st = StubChannelState(start_time=0, tx_node=StubTxNode(1),
                              rx_nodes=[rx])
        handle.note_cfr(StubRequest(tx_node=1, time=0), StubResponse(csi=[st]), 0.01)
        snap = dash.collector.snapshot()
        assert snap["runtime"]["csi_requests_total"] == 1
        assert snap["runtime"]["csi_samples_total"] == 0

    def test_note_cfr_never_raises(self):
        dash, env = self._opened()
        handle = env._dashboard

        class Broken:
            channel_state_response = None  # attribute access raises

        handle.note_cfr(StubRequest(), Broken(), 0.0)  # no exception
        # a subsequent healthy feed still works
        h = np.ones((1, 1, 2), dtype=complex)
        rx = wire_cfr(h)
        st = StubChannelState(start_time=0, tx_node=StubTxNode(1),
                              rx_nodes=[rx])
        handle.note_cfr(StubRequest(tx_node=1, time=0), StubResponse(csi=[st]), 0.01)
        assert dash.collector.snapshot()["runtime"]["csi_requests_total"] == 1

    def test_trail_history_bounded(self):
        dash = make_dashboard()
        env = FakeEnv()
        dash.prepare(env)
        dash.opened(1, munich_init(), env, dash.collector)
        mob = dash._env_provider().node_info[0]
        h = np.ones((1, 1, 1), dtype=complex)
        for i in range(TRAIL_HISTORY_MAX + 50):
            rx = wire_cfr(h)
            rx.position = StubVector(float(i), 0.0, 0.0)
            st = StubChannelState(start_time=i, tx_node=StubTxNode(1),
                                  rx_nodes=[rx])
            dash._note_cfr(dash._sessions[1], StubRequest(tx_node=1, time=i),
                           StubResponse(csi=[st]), 0.001)
        assert len(mob.pos_history) == TRAIL_HISTORY_MAX
        assert max(mob.pos_history) == TRAIL_HISTORY_MAX + 49


# ------------------------------------------------- Tc + look-ahead (phase 2)

class TestTcAndLookahead:
    """Phase 2: Tc + look-ahead depth derived from the protobuf reply."""

    def _opened(self):
        dash = make_dashboard()
        env = FakeEnv()
        col = dash.prepare(env)
        dash.opened(1, munich_init(), env, col)
        return dash, env

    def test_tc_extracted_from_first_state_window(self):
        dash, env = self._opened()
        # Server sets end_time = start_time + Tc - 1 (mode 3). Tc = 4 ms.
        tc_ns = 4_000_000
        start = 1_000_000_000
        rx = wire_cfr(np.ones((1, 1, 2), dtype=complex), wb_loss_db=0.0)
        st = StubChannelState(start_time=start, end_time=start + tc_ns - 1,
                              tx_node=StubTxNode(1), rx_nodes=[rx])
        env._dashboard.note_cfr(StubRequest(tx_node=1, time=start),
                                StubResponse(csi=[st]), 0.05)
        meta = dash.collector.snapshot()["server"]["last_csi_meta"]
        assert meta["tc_ms"] == pytest.approx(tc_ns / 1e6, abs=1e-6)

    def test_tc_none_when_end_time_unset(self):
        dash, env = self._opened()
        rx = wire_cfr(np.ones((1, 1, 2), dtype=complex))
        st = StubChannelState(start_time=0, end_time=0,   # proto3 unset
                              tx_node=StubTxNode(1), rx_nodes=[rx])
        env._dashboard.note_cfr(StubRequest(tx_node=1, time=0),
                                StubResponse(csi=[st]), 0.05)
        meta = dash.collector.snapshot()["server"]["last_csi_meta"]
        assert meta["tc_ms"] is None

    def test_lookahead_states_and_peak_from_reply_count(self):
        dash, env = self._opened()
        h = np.ones((1, 1, 2), dtype=complex)
        tc_ns = 3_900_000

        def reply_with(n_states):
            states = []
            for i in range(n_states):
                rx = wire_cfr(h, wb_loss_db=60.0 + i)
                states.append(StubChannelState(
                    start_time=i * tc_ns, end_time=i * tc_ns + tc_ns - 1,
                    tx_node=StubTxNode(1), rx_nodes=[rx]))
            return StubResponse(csi=states)

        # 4 look-ahead steps, 1 rx node -> current_states = 4 * 1 = 4
        env._dashboard.note_cfr(StubRequest(tx_node=1, time=0),
                                reply_with(4), 0.05)
        la = dash.collector.snapshot()["runtime"]["lookahead"]
        assert la["current_states"] == 4
        assert la["peak_states"] == 4
        assert la["depth"] == 4          # router depth (time steps) wins
        # A deeper reply raises the peak; current follows the latest reply.
        env._dashboard.note_cfr(StubRequest(tx_node=1, time=0),
                                reply_with(6), 0.05)
        la = dash.collector.snapshot()["runtime"]["lookahead"]
        assert la["current_states"] == 6
        assert la["peak_states"] == 6
        # A shallower reply lowers current but NOT the peak.
        env._dashboard.note_cfr(StubRequest(tx_node=1, time=0),
                                reply_with(2), 0.05)
        la = dash.collector.snapshot()["runtime"]["lookahead"]
        assert la["current_states"] == 2
        assert la["peak_states"] == 6

    def test_lookahead_meta_carries_states_and_nrx(self):
        dash, env = self._opened()
        h = np.ones((1, 1, 2), dtype=complex)
        rx = wire_cfr(h)
        st = StubChannelState(start_time=0, end_time=1_000_000,
                              tx_node=StubTxNode(1), rx_nodes=[rx])
        env._dashboard.note_cfr(StubRequest(tx_node=1, time=0),
                                StubResponse(csi=[st, st]), 0.05)
        meta = dash.collector.snapshot()["server"]["last_csi_meta"]
        assert meta["lookahead_states"] == 2
        assert meta["lookahead_n_rx"] == 1

    def test_single_state_fallback_does_not_move_lookahead_tracker(self):
        # Mode-2 fallback (1 state = current only, e.g. mobile TX node) must
        # not make "current" flicker between 1 and the LAH depth: only replies
        # with MORE than one state feed the tracker. The per-request meta
        # still reports the raw count (1).
        dash, env = self._opened()
        h = np.ones((1, 1, 2), dtype=complex)
        rx = wire_cfr(h)
        st = StubChannelState(start_time=0, end_time=1_000_000,
                              tx_node=StubTxNode(1), rx_nodes=[rx])
        env._dashboard.note_cfr(StubRequest(tx_node=1, time=0),
                                StubResponse(csi=[st]), 0.05)
        la = dash.collector.snapshot()["runtime"]["lookahead"]
        assert la["current_states"] == 0 and la["peak_states"] == 0
        meta = dash.collector.snapshot()["server"]["last_csi_meta"]
        assert meta["lookahead_states"] == 1        # raw count still reported
        assert meta["lookahead_n_rx"] == 1
        # A genuine LAH reply (depth > 1) then moves current/peak as before.
        tc_ns = 3_900_000
        states = [StubChannelState(
                      start_time=i * tc_ns, end_time=i * tc_ns + tc_ns - 1,
                      tx_node=StubTxNode(1), rx_nodes=[wire_cfr(h)])
                  for i in range(3)]
        env._dashboard.note_cfr(StubRequest(tx_node=1, time=0),
                                StubResponse(csi=states), 0.05)
        la = dash.collector.snapshot()["runtime"]["lookahead"]
        assert la["current_states"] == 3 and la["peak_states"] == 3
        assert la["depth"] == 3
        # A later single-state fallback leaves the tracker at 3/3/3.
        env._dashboard.note_cfr(StubRequest(tx_node=1, time=0),
                                StubResponse(csi=[st]), 0.05)
        la = dash.collector.snapshot()["runtime"]["lookahead"]
        assert la["current_states"] == 3 and la["peak_states"] == 3
        assert la["depth"] == 3


# ------------------------------------------------------------- multi-session

class TestMultiSession:
    """Phase 1: per-session collectors, registry, retention, resolution."""

    def _open(self, dash, number):
        env = FakeEnv()
        col = dash.prepare(env)
        dash.opened(number, munich_init(), env, col)
        return env, col

    def test_two_sessions_have_separate_collectors(self):
        dash = make_dashboard()
        env1, col1 = self._open(dash, 1)
        env2, col2 = self._open(dash, 2)
        assert col1 is not col2
        assert dash._sessions[1].collector is col1
        assert dash._sessions[2].collector is col2
        # default session = newest active
        assert dash.collector is col2

    def test_metrics_isolated_between_sessions(self):
        dash = make_dashboard()
        env1, col1 = self._open(dash, 1)
        env2, col2 = self._open(dash, 2)
        h = np.ones((1, 1, 2), dtype=complex)
        rx = wire_cfr(h, wb_loss_db=50.0)
        st = StubChannelState(start_time=0, end_time=1_000_000,
                              tx_node=StubTxNode(1), rx_nodes=[rx])
        # Feed CFR into session 1 ONLY.
        env1._dashboard.note_cfr(StubRequest(tx_node=1, time=0),
                                 StubResponse(csi=[st]), 0.05)
        assert col1.counters()["csi_requests_total"] == 1
        assert col2.counters()["csi_requests_total"] == 0
        assert col1.snapshot()["snr_metric"]["links"] != {}
        assert col2.snapshot()["snr_metric"]["links"] == {}

    def test_session_list_payload(self):
        dash = make_dashboard()
        self._open(dash, 1)
        self._open(dash, 2)
        payload = dash._sessions_provider()
        assert payload["default"] == 2          # newest active
        nums = [s["number"] for s in payload["sessions"]]
        assert sorted(nums) == [1, 2]
        # newest first
        assert nums == [2, 1]
        by_num = {s["number"]: s for s in payload["sessions"]}
        assert by_num[1]["status"] == "active"
        assert by_num[1]["mode"] == 3
        assert by_num[1]["scene"] == "munich-outdoor.xml"

    def test_resolve_session_default_and_explicit(self):
        dash = make_dashboard()
        self._open(dash, 1)
        self._open(dash, 2)
        # None -> newest active (session 2)
        ctx = dash._resolve_session(None)
        assert ctx is not None and ctx.number == 2
        assert ctx.collector is dash._sessions[2].collector
        # explicit -> that session
        ctx1 = dash._resolve_session(1)
        assert ctx1.number == 1
        assert ctx1.collector is dash._sessions[1].collector
        # unknown number falls back to default (graceful degradation)
        ctx_x = dash._resolve_session(99)
        assert ctx_x.number == 2

    def test_resolve_session_none_when_no_sessions(self):
        dash = make_dashboard()
        assert dash._resolve_session(None) is None

    def test_closed_session_retained_up_to_max(self):
        dash = make_dashboard(recent_max=3)
        # Open + close 5 sessions; only the last 3 closed stay retained.
        for n in range(1, 6):
            self._open(dash, n)
            dash.closed(n)
        assert list(dash._recent.keys()) == [3, 4, 5]   # oldest (1,2) evicted
        assert dash._last_state.number == 5
        # default falls back to the most recent retained (closed) session
        ctx = dash._resolve_session(None)
        assert ctx.number == 5
        assert ctx.status == "closed"
        # an evicted session is unknown -> falls back to default
        assert dash._resolve_session(1).number == 5

    def test_reopen_same_number_drops_retained_copy(self):
        dash = make_dashboard()
        self._open(dash, 1)
        dash.closed(1)
        assert 1 in dash._recent
        # Re-open number 1 (number reuse) must not keep the stale closed copy.
        self._open(dash, 1)
        assert 1 not in dash._recent
        assert dash._sessions[1].status == "active"

    def test_http_sessions_and_snapshot_endpoints(self):
        import json
        import urllib.request
        dash = make_dashboard()
        env1, _ = self._open(dash, 1)
        env2, _ = self._open(dash, 2)
        port = dash.start(http_port=0)
        try:
            base = f"http://127.0.0.1:{port}"
            with urllib.request.urlopen(f"{base}/api/sessions", timeout=5) as r:
                payload = json.loads(r.read())
            assert payload["default"] == 2
            assert sorted(s["number"] for s in payload["sessions"]) == [1, 2]
            # snapshot without ?session -> default (session 2)
            with urllib.request.urlopen(f"{base}/api/snapshot", timeout=5) as r:
                snap = json.loads(r.read())
            assert snap["config"]["mode"] == 3
            # snapshot for explicit session 1
            with urllib.request.urlopen(f"{base}/api/snapshot?session=1",
                                        timeout=5) as r:
                snap1 = json.loads(r.read())
            assert snap1["config"]["mode"] == 3
            # trajectory per session
            with urllib.request.urlopen(f"{base}/api/trajectory?session=1",
                                        timeout=5) as r:
                traj = json.loads(r.read())
            assert "nodes" in traj
        finally:
            dash.stop()

    def test_live_collectors_include_active_and_recent(self):
        dash = make_dashboard(recent_max=5)
        self._open(dash, 1)
        self._open(dash, 2)
        dash.closed(1)
        cols = dash._live_collectors()
        # both the active session and the retained closed one are present
        assert dash._sessions[2].collector in cols
        assert dash._recent[1].collector in cols
        assert len(cols) == 2


# ---------------------------------------------------------------- HTTP

class TestHttp:
    def test_start_serves_health_snapshot_and_stop(self):
        dash = make_dashboard()
        env = FakeEnv()
        dash.prepare(env)
        dash.opened(1, munich_init(), env, dash.collector)
        port = dash.start(http_port=0)
        try:
            assert port and port > 0
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/healthz",
                                        timeout=5) as resp:
                assert resp.read() == b"ok"
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/snapshot",
                                        timeout=5) as resp:
                import json
                snap = json.loads(resp.read())
            assert snap["server"]["state"] == "initialized"
            assert snap["config"]["mode"] == 3
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=5) as resp:
                assert b"<html" in resp.read().lower()
        finally:
            dash.stop()

    def test_start_is_fail_soft_on_busy_port(self):
        import socket
        blocker = socket.socket()
        blocker.bind(("127.0.0.1", 0))
        blocker.listen(1)
        busy_port = blocker.getsockname()[1]
        try:
            dash = make_dashboard()
            assert dash.start(http_port=busy_port) is None
            assert dash._server is None
        finally:
            blocker.close()

    def test_rt_mode_setter_disabled_for_isolated(self):
        dash = make_dashboard(rt_mode_control=False)
        assert dash._rt_mode_setter() is None

    def test_rt_mode_setter_calls_env(self):
        calls = []

        class RtEnv(FakeEnv):
            def set_rt_mode(self, mode):
                calls.append(mode)
                return {"mode": mode}

        dash = make_dashboard(rt_mode_control=True)
        env = RtEnv()
        dash.prepare(env)
        dash.opened(1, munich_init(), env, dash.collector)
        setter = dash._rt_mode_setter()
        assert setter is not None
        assert setter(2) == {"mode": 2}
        assert calls == [2]

    def test_rt_mode_setter_mirrors_active_mode_on_view(self):
        # Phase 3 live display: after an acked runtime switch the setter
        # re-mirrors the active rt_mode onto the session view, so the
        # collector's live pull (SSE snapshot -> RT card + "RT mode" row)
        # follows the switch instead of the initial handshake value. This is
        # the dashboard half of the worker control channel; the worker half
        # (journaling so a restart re-applies it) is tested in ns3sionna.
        switches = []

        class RtEnv(FakeEnv):
            # Isolated worker shape: reports its INITIAL bundle at startup.
            backend = {"rt_backend": "cuda_ad_mono_polarized", "uses_gpu": True,
                       "config": {"rt_mode": 1}}

            def set_rt_mode(self, mode):
                switches.append(mode)
                return {"name": "ultra", "rt_max_depth": 7,
                        "rt_samples_per_src": 3 * 10 ** 6}

        dash = make_dashboard(rt_mode_control=True)
        env = RtEnv()
        dash.prepare(env)
        dash.opened(1, munich_init(), env, dash.collector)
        # opened() surfaced the INITIAL rt_mode=1 from the worker bundle.
        assert dash._env_provider().rt_mode == 1
        setter = dash._rt_mode_setter()
        assert setter is not None
        preset = setter(3)
        # The acked preset is returned verbatim (the UI reads preset.name).
        assert preset["name"] == "ultra"
        assert switches == [3]
        # The setter re-mirrored the acked mode onto the view -> the live
        # snapshot (RT card + config row) now reports the ACTIVE bundle.
        assert dash._env_provider().rt_mode == 3
        rt = dash.collector.snapshot()["config"]["rt"]
        assert rt["rt_mode"] == 3

    def test_rt_mode_setter_raises_without_env_support(self):
        dash = make_dashboard(rt_mode_control=True)
        env = FakeEnv()  # no set_rt_mode
        dash.prepare(env)
        dash.opened(1, munich_init(), env, dash.collector)
        with pytest.raises(RuntimeError):
            dash._rt_mode_setter()(1)