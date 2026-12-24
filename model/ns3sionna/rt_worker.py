"""Experimental, in-memory checkpoint/replay for a serial RT session."""

from dataclasses import dataclass
import logging
import multiprocessing


class WorkerUnavailable(RuntimeError):
    """The worker exited or did not respond before the deadline."""


@dataclass
class CheckpointReply:
    payload: bytes
    checkpoint: bytes


def _serve(connection, factory):
    with connection:
        try:
            session = factory()
            # Handshake doubles as a one-shot backend report: the factory may
            # attach a JSON-serialisable ``backend`` (e.g. the worker's Mitsuba
            # variant / GPU flag). The supervisor stores it for the dashboard;
            # a factory without one reports None (fail-soft, unchanged wire
            # replay/restore behaviour).
            connection.send((True, getattr(session, "backend", None)))
            while True:
                request = connection.recv_bytes()
                if request[:1] == b"\x01":
                    session.restore(request[1:])
                    connection.send((True, b""))
                    continue
                response = session(request[1:])
                if not isinstance(response, (bytes, CheckpointReply)):
                    raise TypeError("Worker response must be bytes")
                connection.send((True, response))
        except (EOFError, BrokenPipeError):
            return
        except Exception as error:
            connection.send((False, str(error)))


class ReplayWorker:
    """Own one spawned worker and replay acknowledged inputs after a crash.

    The factory must return a callable that consumes and produces bytes.
    A failed or ambiguous operation poisons the session if recovery fails.
    """

    def __init__(self, factory, *, timeout=30, max_journal_bytes=16 * 1024 * 1024):
        if timeout <= 0 or max_journal_bytes <= 0:
            raise ValueError("Worker limits must be positive")
        self.factory = factory
        self.timeout = timeout
        self.max_journal_bytes = max_journal_bytes
        self._context = multiprocessing.get_context("spawn")
        self._journal = []
        self._size = 0
        self._checkpoint = None
        self._process = None
        self._connection = None
        self._closed = False
        self.restarts = 0
        self._backend = None

    def _receive(self):
        try:
            if not self._connection.poll(self.timeout):
                raise WorkerUnavailable("RT worker response timed out")
            success, result = self._connection.recv()
        except (EOFError, OSError) as error:
            raise WorkerUnavailable("RT worker exited") from error
        if not success:
            raise RuntimeError(f"RT worker rejected request: {result}")
        return result

    def _start(self):
        parent, child = self._context.Pipe()
        process = self._context.Process(target=_serve, args=(child, self.factory), daemon=True)
        try:
            process.start()
        except BaseException:
            parent.close()
            raise
        finally:
            child.close()
        self._process = process
        self._connection = parent
        self._backend = self._receive()

    @property
    def backend(self):
        """Backend report from the worker's startup handshake (or None)."""
        return self._backend

    def _exchange(self, request, *, restore=False):
        try:
            self._connection.send_bytes((b"\x01" if restore else b"\x00") + request)
        except (EOFError, OSError) as error:
            raise WorkerUnavailable("RT worker disconnected") from error
        return self._receive()

    def _stop(self):
        if self._connection is not None:
            self._connection.close()
            self._connection = None
        if self._process is not None:
            self._process.join(0.1)
            if self._process.is_alive():
                self._process.kill()
                self._process.join()
            self._process.close()
            self._process = None

    def request(self, payload, *, remember=True):
        if self._closed:
            raise RuntimeError("RT worker session is closed")
        if not isinstance(payload, bytes):
            raise TypeError("Worker request must be bytes")
        size = len(payload) + 32 if remember else 0  # Account for journal overhead.
        if self._size + size > self.max_journal_bytes:
            raise ValueError("RT worker journal limit exceeded")
        try:
            try:
                if self._process is None:
                    self._start()
                result = self._exchange(payload)
            except WorkerUnavailable as error:
                logging.warning("Restarting RT worker and replaying %d inputs: %s",
                                len(self._journal), error)
                self._stop()
                self.restarts += 1
                self._start()
                for committed in self._journal:
                    self._exchange(committed)
                if self._checkpoint is not None:
                    self._exchange(self._checkpoint, restore=True)
                result = self._exchange(payload)
        except BaseException:
            self.close()
            raise
        if isinstance(result, CheckpointReply):
            if self._size + size + len(result.checkpoint) > self.max_journal_bytes:
                self.close()
                raise ValueError("RT worker checkpoint limit exceeded")
            self._checkpoint = result.checkpoint
            result = result.payload
        if remember:
            self._journal.append(payload)
            self._size += size
        return result

    def close(self):
        self._closed = True
        self._stop()
        self._journal.clear()
        self._checkpoint = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
