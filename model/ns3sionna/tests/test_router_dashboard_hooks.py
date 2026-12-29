"""CPU-only tests for the ROUTER's dashboard hook wiring (no Sionna/GPU/ZMQ).

Covers the two pieces that make ``--dashboard`` work with isolated workers
(checkpoint modes):

* ``resolve_execution_mode``: ``--dashboard`` is orthogonal to the execution
  mode (it no longer forces in-process), while ``--rt-mode`` presets stay
  in-process-only and checkpoint modes stay isolated-only.
* ``SessionRouter`` hook lifecycle driven through ``dispatch()`` with real
  serialized protobuf messages: prepare -> opened -> note_cfr -> closed, plus
  the fail-soft contract (a raising dashboard never kills a session).
"""
import io
import logging
import unittest

from common import message_pb2
from ns3sionna_router import SessionRouter, build_parser, resolve_execution_mode


class FakeResourceLimits:
    def check(self, size, name):
        return None


class FakeEnv:
    """Minimal SionnaEnv stand-in: fills a one-subcarrier CFR reply."""

    def __init__(self, init_ok=True):
        self.resource_limits = FakeResourceLimits()
        self.init_ok = init_ok
        self.inits = 0

    def init_simulation_env(self, init):
        self.inits += 1
        return (self.init_ok, "" if self.init_ok else "init failed")

    def compute_cfr(self, request, reply):
        csi = reply.channel_state_response.csi.add()
        csi.start_time = request.time
        csi.tx_node.id = request.tx_node
        csi.tx_node.position.x = 8.5
        rx = csi.rx_nodes.add()
        rx.id = request.rx_node
        rx.position.x = 25.0
        rx.wb_loss = 60.0
        rx.frequencies.extend([0])
        rx.csi_real.extend([1.0])
        rx.csi_imag.extend([0.0])
        rx.num_rx_antennas = 1
        rx.num_tx_antennas = 1


class RecordingHandle:
    """What RouterDashboard.prepare() attaches as env._dashboard."""

    def __init__(self, recorder):
        self._recorder = recorder
        self.raise_on_note = False

    def note_cfr(self, request, reply, latency_s):
        if self.raise_on_note:
            raise RuntimeError("dashboard note_cfr boom")
        self._recorder.append(("note_cfr", request.tx_node, request.time))


class RecordingDashboard:
    def __init__(self, fail_prepare=False, fail_opened=False,
                 fail_closed=False, fail_note=False):
        self.calls = []
        self.fail_prepare = fail_prepare
        self.fail_opened = fail_opened
        self.fail_closed = fail_closed
        self.fail_note = fail_note

    def prepare(self, env):
        if self.fail_prepare:
            raise RuntimeError("dashboard prepare boom")
        self.calls.append("prepare")
        env._dashboard = RecordingHandle(self.calls)
        if self.fail_note:
            env._dashboard.raise_on_note = True
        return object()  # collector stand-in

    def opened(self, number, init, env, collector):
        if self.fail_opened:
            raise RuntimeError("dashboard opened boom")
        self.calls.append(("opened", number, init.scene_fname))

    def closed(self, number):
        if self.fail_closed:
            raise RuntimeError("dashboard closed boom")
        self.calls.append(("closed", number))


def wrap(payload):
    return message_pb2.Wrapper(), payload


def init_payload(scene="munich-outdoor.xml", mode=3):
    wrapper = message_pb2.Wrapper()
    wrapper.sim_init_msg.scene_fname = scene
    wrapper.sim_init_msg.mode = mode
    return wrapper.SerializeToString()


def cfr_payload(tx=1, rx=0, time=100):
    wrapper = message_pb2.Wrapper()
    wrapper.channel_state_request.tx_node = tx
    wrapper.channel_state_request.rx_node = rx
    wrapper.channel_state_request.time = time
    return wrapper.SerializeToString()


def close_payload():
    wrapper = message_pb2.Wrapper()
    wrapper.sim_close_request.SetInParent()
    return wrapper.SerializeToString()


class TestResolveExecutionMode(unittest.TestCase):
    def setUp(self):
        self.parser = build_parser()

    def mode(self, argv):
        return resolve_execution_mode(self.parser.parse_args(argv), self.parser)

    def test_demo_command_is_isolated_with_dashboard(self):
        # The Munich demo command: --dashboard must NOT force in-process.
        self.assertTrue(self.mode(["--rt-fast", "--mobility-checkpoint",
                                   "--dashboard"]))

    def test_dashboard_alone_defaults_to_isolated(self):
        self.assertTrue(self.mode(["--dashboard"]))

    def test_dashboard_with_in_process(self):
        self.assertFalse(self.mode(["--dashboard", "--in-process"]))

    def test_rt_mode_keeps_recovery_unless_in_process_is_explicit(self):
        self.assertTrue(self.mode(["--rt-mode", "1"]))
        self.assertTrue(self.mode(["--rt-mode", "1", "--dashboard"]))
        self.assertTrue(self.mode(["--isolated-worker", "--rt-mode", "1"]))
        self.assertFalse(self.mode(["--in-process", "--rt-mode", "1"]))

    def test_checkpoint_requires_isolated(self):
        for flag in ("--static-checkpoint", "--replay"):
            with self.assertRaises(SystemExit):
                self.mode(["--in-process", flag])

    def test_default_is_isolated(self):
        self.assertTrue(self.mode([]))
        self.assertTrue(self.mode(["--rt-fast"]))


class TestRouterDashboardHooks(unittest.TestCase):
    def setUp(self):
        # Anaconda's logging.exception() calls basicConfig() when the root
        # logger has no handlers, leaking a stderr-bound handler across tests
        # (and vanilla CPython routes to a lastResort handler bound at import
        # time). Install an explicit StringIO handler so the fail-soft log
        # assertions are deterministic in every environment and order.
        self._saved_handlers = logging.root.handlers[:]
        self.log_stream = io.StringIO()
        logging.root.addHandler(logging.StreamHandler(self.log_stream))

    def tearDown(self):
        logging.root.handlers = self._saved_handlers

    def _router(self, dashboard):
        router = SessionRouter(lambda: FakeEnv(), max_sessions=2,
                               idle_timeout=300.0)
        router.dashboard = dashboard
        return router

    def test_hook_lifecycle(self):
        dash = RecordingDashboard()
        router = self._router(dash)
        ack = router.dispatch("peer1", init_payload())
        self.assertTrue(ack.sim_ack.no_error)
        reply = router.dispatch("peer1", cfr_payload(time=100))
        close = router.dispatch("peer1", close_payload())
        self.assertTrue(close.sim_ack.no_error)
        self.assertEqual(dash.calls,
                         ["prepare", ("opened", 1, "munich-outdoor.xml"),
                          ("note_cfr", 1, 100), ("closed", 1)])
        # The CFR reply itself is unaffected by the dashboard hook.
        self.assertEqual(len(reply.channel_state_response.csi), 1)

    def test_prepare_failure_keeps_session_serving(self):
        dash = RecordingDashboard(fail_prepare=True)
        router = self._router(dash)
        ack = router.dispatch("peer1", init_payload())
        self.assertTrue(ack.sim_ack.no_error)
        reply = router.dispatch("peer1", cfr_payload())
        self.assertEqual(len(reply.channel_state_response.csi), 1)
        self.assertIn("dashboard prepare boom", self.log_stream.getvalue())

    def test_opened_failure_keeps_session_serving(self):
        dash = RecordingDashboard(fail_opened=True)
        router = self._router(dash)
        ack = router.dispatch("peer1", init_payload())
        self.assertTrue(ack.sim_ack.no_error)
        reply = router.dispatch("peer1", cfr_payload())
        self.assertEqual(len(reply.channel_state_response.csi), 1)
        self.assertIn("dashboard opened boom", self.log_stream.getvalue())

    def test_note_cfr_failure_keeps_reply_intact(self):
        dash = RecordingDashboard(fail_note=True)
        router = self._router(dash)
        router.dispatch("peer1", init_payload())
        reply = router.dispatch("peer1", cfr_payload())
        self.assertEqual(len(reply.channel_state_response.csi), 1)
        self.assertIn("note_cfr boom", self.log_stream.getvalue())

    def test_closed_failure_does_not_break_close(self):
        dash = RecordingDashboard(fail_closed=True)
        router = self._router(dash)
        router.dispatch("peer1", init_payload())
        close = router.dispatch("peer1", close_payload())
        self.assertTrue(close.sim_ack.no_error)
        self.assertNotIn("peer1", router.sessions)

    def test_init_failure_releases_without_opened(self):
        class FailingEnv(FakeEnv):
            def __init__(self):
                super().__init__(init_ok=False)

        dash = RecordingDashboard()
        router = SessionRouter(lambda: FailingEnv(), max_sessions=2,
                               idle_timeout=300.0)
        router.dashboard = dash
        ack = router.dispatch("peer1", init_payload())
        self.assertFalse(ack.sim_ack.no_error)
        self.assertEqual(dash.calls, ["prepare"])  # no opened, no closed
        self.assertNotIn("peer1", router.sessions)


if __name__ == "__main__":
    unittest.main()