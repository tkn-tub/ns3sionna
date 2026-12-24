import os
from dataclasses import dataclass
from pathlib import Path
import tempfile
import unittest

from rt_worker import CheckpointReply, ReplayWorker, WorkerUnavailable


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
