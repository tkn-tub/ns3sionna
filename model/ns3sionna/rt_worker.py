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
                if request[:1] == b"\x02":
                    # Control command (router<->worker internal; the shared
                    # Wrapper proto stays untouched). The factory-attached
                    # ``control`` handler applies it and returns a bytes ack;
                    # a handler that rejects the command reports the error in
                    # its ack instead of raising, so an invalid control value
                    # never tears the session down. Factories without a
                    # control handler fail the exchange with AttributeError
                    # (version mismatch -> loud, not silent).
                    response = session.control(request[1:])
                    if not isinstance(response, bytes):
                        raise TypeError("Worker control response must be bytes")
                    connection.send((True, response))
                    continue
                handler = session
                if request[:1] == b"\x03":
                    handler = getattr(session, "replay_checkpoint_input", session)
                response = handler(request[1:])
                if not isinstance(response, (bytes, CheckpointReply)):
                    raise TypeError("Worker response must be bytes")
                connection.send((True, response))
        except WorkerUnavailable as error:
            connection.send((False, error))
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
            if isinstance(result, WorkerUnavailable):
                raise result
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

    def _exchange(self, wire):
        """Send one prefixed wire message and await the reply.

        ``wire`` carries the dispatch prefix that ``_serve`` branches on:
        ``\\x00`` operation, ``\\x01`` restore checkpoint, ``\\x02`` control,
        ``\\x03`` replay before restoring a checkpoint.
        """
        try:
            self._connection.send_bytes(wire)
        except (EOFError, OSError) as error:
            raise WorkerUnavailable("RT worker disconnected") from error
        return self._receive()

    def _replay(self):
        """Replay journaled wire messages, then the latest checkpoint.

        The journal stores prefixed wire bytes, so a journaled control
        command (``\\x02``, e.g. a runtime rt_mode switch) is replayed as a
        control command. The checkpoint pickle carries committed simulation
        state and the last IRS update. It excludes rt_mode so the restored
        state cannot clobber the replayed RT preset.
        """
        for committed in self._journal:
            if self._checkpoint is not None and committed[:1] == b"\x00":
                # Stateful workers can reopen external outputs without truncating them.
                committed = b"\x03" + committed[1:]
            self._exchange(committed)
        if self._checkpoint is not None:
            self._exchange(b"\x01" + self._checkpoint)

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
        wire = b"\x00" + payload
        # Journal accounting stays payload-based + a fixed per-entry overhead
        # (the 1-byte dispatch prefix is part of that overhead, like the list
        # bookkeeping it approximates). The journal itself stores the prefixed
        # wire bytes so recovery can replay them verbatim.
        size = len(payload) + 32 if remember else 0
        if self._size + size > self.max_journal_bytes:
            raise ValueError("RT worker journal limit exceeded")
        try:
            try:
                if self._process is None:
                    self._start()
                result = self._exchange(wire)
            except WorkerUnavailable as error:
                logging.warning("Restarting RT worker and replaying %d inputs: %s",
                                len(self._journal), error)
                self._stop()
                self.restarts += 1
                self._start()
                self._replay()
                result = self._exchange(wire)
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
            self._journal.append(wire)
            self._size += size
        return result

    def control(self, payload):
        """Send a ``\\x02`` control command and journal it like a request.

        Control commands change runtime state (the RT parameter bundle)
        instead of producing channel data. Journaling them is what lets a
        worker restart re-apply them (see :meth:`_replay`); the checkpoint
        restore that follows the replay never carries rt_mode, so the
        re-applied control state survives. The worker's control handler
        acks with a JSON payload and reports an invalid command as an error
        ack, so a bad control value never tears the session down.

        Unlike :meth:`request`, this does NOT enforce ``max_journal_bytes``:
        that limit guards against unbounded journaled CSI volume, while
        control commands are rare and tiny (a mode number) and MUST be
        journaled for the mode to survive a restart. A control entry can
        therefore nudge the journal a few dozen bytes past the soft limit.
        """
        if self._closed:
            raise RuntimeError("RT worker session is closed")
        if not isinstance(payload, bytes):
            raise TypeError("Worker control payload must be bytes")
        wire = b"\x02" + payload
        try:
            try:
                if self._process is None:
                    self._start()
                result = self._exchange(wire)
            except WorkerUnavailable as error:
                logging.warning("Restarting RT worker and replaying %d inputs: %s",
                                len(self._journal), error)
                self._stop()
                self.restarts += 1
                self._start()
                self._replay()
                result = self._exchange(wire)
        except BaseException:
            self.close()
            raise
        # Same payload-based journal accounting as request(): the prefixed wire
        # bytes are stored, the size tracks payload + fixed per-entry overhead.
        self._journal.append(wire)
        self._size += len(payload) + 32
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
