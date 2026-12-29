import json
import os
from dataclasses import dataclass
from pathlib import Path
import tempfile
import threading
import unittest

from common import message_pb2
from rt_worker import CheckpointReply, ReplayWorker, WorkerUnavailable
from rt_worker_session import IsolatedSession


@dataclass
class FakeFactory:
    marker: Path

    def __call__(self):
        total = 0

        def request(payload):
            nonlocal total
            if payload == b"fatal":
                os._exit(86)
            if payload == b"crash-once":
                total += 4
                if not self.marker.exists():
                    self.marker.touch()
                    os._exit(86)
            else:
                total += int(payload)
            return str(total).encode()

        return request


@dataclass
class CheckpointFactory:
    trace: Path

    def __call__(self):
        total = 0

        def request(payload):
            nonlocal total
            with self.trace.open("ab") as stream:
                stream.write(payload + b"\n")
            if payload == b"again":
                total += 4
                if self.trace.read_bytes().count(b"again\n") == 1:
                    os._exit(86)
            else:
                total += int(payload)
            value = str(total).encode()
            return CheckpointReply(value, value)

        def restore(payload):
            nonlocal total
            total = int(payload)

        request.restore = restore
        return request


@dataclass
class ControlTraceFactory:
    """Session factory with a control handler, mirroring the shape
    rt_worker_session.SessionFactory produces (a callable with ``.control`` /
    ``.restore`` / ``.backend`` attached).

    Every control invocation appends its payload to ``trace`` so tests can
    verify the ``\\x02`` wire path was exercised AND that journaled controls
    are re-applied after a worker restart. ``crash_marker`` makes the first
    ``b"crash-once"`` request ``os._exit(86)`` (like FakeFactory), triggering
    one recovery/replay cycle.
    """
    trace: Path
    crash_marker: Path = None

    def __call__(self):
        def request(payload):
            if payload == b"crash-once" and self.crash_marker is not None:
                if not self.crash_marker.exists():
                    self.crash_marker.touch()
                    os._exit(86)
            return b"ok:" + payload

        def control(payload):
            with self.trace.open("ab") as stream:
                stream.write(payload + b"\n")
            mode = json.loads(payload)["mode"]
            return json.dumps({"ok": True, "mode": mode,
                               "preset": {"name": str(mode)}}).encode()

        def restore(payload):
            pass

        request.restore = restore
        request.control = control
        request.backend = {"rt_backend": "fake", "uses_gpu": False}
        return request


class ReplayTest(unittest.TestCase):
    def test_worker_crash_restores_committed_state_and_retries_once(self):
        with tempfile.TemporaryDirectory() as tmp:
            with ReplayWorker(FakeFactory(Path(tmp) / "crashed")) as worker:
                self.assertEqual(worker.request(b"3"), b"3")
                self.assertEqual(worker.request(b"crash-once"), b"7")
                self.assertEqual(worker.request(b"2"), b"9")
                self.assertEqual(worker.restarts, 1)

    def test_checkpoint_restores_state_without_replaying_committed_work(self):
        with tempfile.TemporaryDirectory() as tmp:
            trace = Path(tmp) / "operations"
            with ReplayWorker(CheckpointFactory(trace)) as worker:
                self.assertEqual(worker.request(b"1"), b"1")
                self.assertEqual(worker.request(b"3", remember=False), b"4")
                self.assertEqual(worker.request(b"again", remember=False), b"8")
                self.assertEqual(worker.restarts, 1)
            self.assertEqual(trace.read_bytes().splitlines(), [b"1", b"3", b"again", b"1", b"again"])

    def test_second_crash_fails_and_closes_session(self):
        with tempfile.TemporaryDirectory() as tmp:
            with ReplayWorker(FakeFactory(Path(tmp) / "crashed")) as worker:
                with self.assertRaises(WorkerUnavailable):
                    worker.request(b"fatal")
                with self.assertRaisesRegex(RuntimeError, "closed"):
                    worker.request(b"1")

    def test_capacity_limit_preserves_committed_state(self):
        with tempfile.TemporaryDirectory() as tmp:
            with ReplayWorker(FakeFactory(Path(tmp) / "crashed"), max_journal_bytes=66) as worker:
                self.assertEqual(worker.request(b"3"), b"3")
                with self.assertRaisesRegex(ValueError, "journal limit"):
                    worker.request(b"12345")
                self.assertEqual(worker.request(b"1"), b"4")

    def test_control_dispatches_via_prefix_and_returns_ack(self):
        # The "\x02" control prefix routes to session.control and the ack is
        # returned to the caller (ReplayWorker.control); the shared Wrapper
        # proto is untouched, so this is purely a router<->worker concern.
        with tempfile.TemporaryDirectory() as tmp:
            trace = Path(tmp) / "controls"
            with ReplayWorker(ControlTraceFactory(trace)) as worker:
                ack = worker.control(b'{"mode": 2}')
            self.assertEqual(json.loads(ack),
                             {"ok": True, "mode": 2, "preset": {"name": "2"}})
            self.assertEqual(trace.read_bytes().splitlines(), [b'{"mode": 2}'])

    def test_control_is_journaled_and_replayed_after_worker_restart(self):
        # The recovery guarantee: a control command is journaled, so when a
        # LATER request crashes the worker, journal replay re-applies it (the
        # control handler runs again with the same payload). This is how
        # rt_mode survives a worker restart — the checkpoint restore that
        # follows the replay never carries rt_mode, so nothing clobbers it.
        with tempfile.TemporaryDirectory() as tmp:
            trace = Path(tmp) / "controls"
            marker = Path(tmp) / "crashed"
            factory = ControlTraceFactory(trace, crash_marker=marker)
            with ReplayWorker(factory) as worker:
                self.assertEqual(worker.request(b"3"), b"ok:3")
                worker.control(b'{"mode": 2}')          # journaled control
                self.assertEqual(worker.request(b"crash-once"), b"ok:crash-once")
                self.assertEqual(worker.restarts, 1)
            # one initial control + one replayed control (same payload).
            self.assertEqual(trace.read_bytes().splitlines(),
                             [b'{"mode": 2}', b'{"mode": 2}'])


@dataclass
class FakeRtEnv:
    """Mimics the SionnaEnv surface IsolatedSession.set_rt_mode relies on:
    strict mode validation + a returned preset bundle. Created in the WORKER
    process (the factory is spawned), so its state is not observable from the
    parent — the ack is the observable contract."""
    rt_mode = 1

    def set_rt_mode(self, mode):
        if mode not in (1, 2, 3):
            raise ValueError(f"rt_mode must be one of [1, 2, 3], got {mode!r}")
        self.rt_mode = mode
        return {"name": {1: "fast", 2: "normal", 3: "ultra"}[mode],
                "rt_max_depth": mode + 2}


@dataclass
class FakeSessionFactory:
    """Mimics rt_worker_session.SessionFactory: a dispatch callable with
    ``.control`` / ``.restore`` / ``.backend`` attached, where ``control``
    applies FakeRtEnv.set_rt_mode and acks with the effective preset (an error
    ack on an invalid mode, never an exception — so a bad value cannot tear
    the session down). Carries the checkpoint flags IsolatedSession.__init__
    reads off the factory."""
    static_checkpoint: bool = False
    mobility_checkpoint: bool = False

    def __call__(self):
        env = FakeRtEnv()

        def dispatch(payload):
            request = message_pb2.Wrapper.FromString(payload)
            operation = request.WhichOneof("msg")
            if operation == "sim_init_msg":
                reply = message_pb2.Wrapper()
                reply.sim_ack.no_error = True
                return reply.SerializeToString()
            if operation == "channel_state_request":
                # Deterministic reply so the concurrency test can prove the
                # pipe stayed coherent (a crosstalked response would surface
                # as a parse/protocol error in compute_cfr).
                reply = message_pb2.Wrapper()
                reply.channel_state_response.SetInParent()
                return reply.SerializeToString()
            raise ValueError(f"Unsupported worker operation: {operation}")

        def control(payload):
            try:
                mode = json.loads(payload)["mode"]
                preset = env.set_rt_mode(mode)
                return json.dumps({"ok": True, "mode": mode,
                                   "preset": preset}).encode()
            except Exception as error:
                return json.dumps({"ok": False, "error": str(error)}).encode()

        def restore(payload):
            pass

        dispatch.control = control
        dispatch.restore = restore
        dispatch.backend = {"rt_backend": "fake", "uses_gpu": False,
                            "config": {"rt_mode": env.rt_mode}}
        return dispatch


class IsolatedSessionControlTest(unittest.TestCase):
    """IsolatedSession.set_rt_mode over the "\\x02" worker control channel."""

    def _session(self):
        return IsolatedSession(FakeSessionFactory(), timeout=30,
                               max_journal_bytes=1024 * 1024)

    def test_default_replays_non_position_session(self):
        session = IsolatedSession(FakeSessionFactory(mobility_checkpoint=None), timeout=30,
                                  max_journal_bytes=1024 * 1024)
        try:
            init = message_pb2.SimInitMessage(mode=1, time_evo_model="doppler")
            self.assertEqual(session.init_simulation_env(init), (True, ""))
            reply = message_pb2.Wrapper()
            session.compute_cfr(message_pb2.ChannelStateRequest(time=1), reply)
            self.assertTrue(reply.HasField("channel_state_response"))
            self.assertFalse(session.checkpoint_only)
        finally:
            session.release()

    def test_set_rt_mode_returns_preset_and_mirrors(self):
        session = self._session()
        try:
            self.assertIsNone(session.rt_mode)      # no switch yet
            preset = session.set_rt_mode(2)
            # The worker's acked preset is returned verbatim (the dashboard
            # control endpoint renders preset.name).
            self.assertEqual(preset["name"], "normal")
            self.assertEqual(preset["rt_max_depth"], 4)
            # The local mirror tracks the ACTIVE mode for the live view.
            self.assertEqual(session.rt_mode, 2)
        finally:
            session.release()

    def test_set_rt_mode_invalid_mode_raises_and_keeps_session(self):
        session = self._session()
        try:
            session.set_rt_mode(1)
            self.assertEqual(session.rt_mode, 1)
            # An invalid mode is rejected by the worker as an error ack and
            # raised here as RuntimeError WITHOUT touching the mirror; the
            # session stays usable (the worker never changed state).
            with self.assertRaises(RuntimeError):
                session.set_rt_mode(9)
            self.assertEqual(session.rt_mode, 1)
            # ... and the session still works afterwards.
            self.assertEqual(session.set_rt_mode(3)["name"], "ultra")
            self.assertEqual(session.rt_mode, 3)
        finally:
            session.release()

    def test_concurrent_control_and_cfr_keep_pipe_coherent(self):
        # The session lock serializes every exchange with the worker: a
        # dashboard set_rt_mode (HTTP thread) must not interleave with a CSI
        # request (router thread) on the strictly request/response pipe. Two
        # control threads and one CSI thread hammer the session at once (a
        # barrier starts them together to open the race window); without the
        # lock, responses would cross between callers. Every control ack must
        # echo its own mode, every compute_cfr must complete, and no thread may
        # hang — the deadlock check: the setter takes only the session lock,
        # the CSI path takes it under SessionManager.lock, never the reverse.
        session = self._session()
        errors = []
        n_each = 25
        barrier = threading.Barrier(3)

        def control_worker(tag):
            try:
                barrier.wait(timeout=30)
                for i in range(n_each):
                    mode = (i % 3) + 1
                    preset = session.set_rt_mode(mode)
                    if preset.get("rt_max_depth") != mode + 2:
                        errors.append(f"{tag}: crosstalk mode {mode} -> {preset}")
            except Exception as error:
                errors.append(f"{tag}: {error!r}")

        def cfr_worker():
            try:
                barrier.wait(timeout=30)
                request = message_pb2.ChannelStateRequest()
                request.tx_node = 1
                request.rx_node = 0
                request.time = 100
                reply = message_pb2.Wrapper()
                for _ in range(n_each):
                    session.compute_cfr(request, reply)
            except Exception as error:
                errors.append(f"cfr: {error!r}")

        try:
            threads = [threading.Thread(target=control_worker, args=(f"c{k}",))
                       for k in range(2)]
            threads.append(threading.Thread(target=cfr_worker))
            for t in threads:
                t.start()
            for t in threads:
                t.join(timeout=60)
            # No deadlock: every thread finished within the join timeout.
            self.assertTrue(all(not t.is_alive() for t in threads),
                            "a thread hung (deadlock?)")
            self.assertEqual(errors, [])
            self.assertIn(session.rt_mode, (1, 2, 3))
        finally:
            session.release()
