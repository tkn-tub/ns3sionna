"""Experimental shared Sionna endpoint for existing ZeroMQ REQ clients."""

import argparse
from dataclasses import dataclass
import json
import logging
from pathlib import Path
from threading import RLock
import time

import numpy as np
from google.protobuf.message import DecodeError
import zmq

from common import message_pb2
from rt_worker_session import IsolatedSession, SessionFactory


@dataclass
class Session:
    env: object
    number: int
    rng_state: tuple
    last_active: float
    requests: int = 0


def ack(success, error=""):
    reply = message_pb2.Wrapper()
    reply.sim_ack.no_error = success
    reply.sim_ack.error_msg = error
    return reply


class SessionRouter:
    def __init__(self, factory, *, max_sessions, idle_timeout, clock=time.monotonic):
        self.factory = factory
        self.max_sessions = max_sessions
        self.idle_timeout = idle_timeout
        self.clock = clock
        self.sessions = {}
        self.next_number = 1
        self.lock = RLock()
        self.dashboard = None

    def event(self, event, session, **fields):
        active = {s.number: s.requests for s in self.sessions.values()}
        record = dict(event=event, session=session.number, requests=session.requests,
                      active=active, **fields)
        print(f"session {json.dumps(record, sort_keys=True)}", flush=True)

    def close(self, peer, event):
        session = self.sessions.pop(peer)
        self.event(event, session)
        if self.dashboard is not None:
            try:
                self.dashboard.closed(session.number)
            except Exception:
                logging.exception("Dashboard close hook failed (non-fatal)")
        self.release(session.env)

    @staticmethod
    def release(env):
        if isinstance(env, IsolatedSession) or hasattr(env, "scene"):
            env.release()

    def expire(self):
        now = self.clock()
        for peer, session in list(self.sessions.items()):
            if now - session.last_active >= self.idle_timeout:
                self.close(peer, "expired")

    def initialize(self, peer, init):
        if peer in self.sessions:
            return ack(False, "Session is already initialized")
        if len(self.sessions) >= self.max_sessions:
            return ack(False, "Active session limit reached")

        previous_rng = np.random.get_state()
        env = None
        try:
            env = self.factory()
            collector = None
            if self.dashboard is not None:
                try:
                    collector = self.dashboard.prepare(env)
                except Exception:
                    logging.exception("Dashboard prepare failed (non-fatal)")
            ok, error = env.init_simulation_env(init)
            if not ok:
                self.release(env)
                return ack(False, error)
            session = Session(env, self.next_number, np.random.get_state(), self.clock())
            self.next_number += 1
            self.sessions[peer] = session
            if collector is not None:
                try:
                    self.dashboard.opened(session.number, init, env, collector)
                except Exception:
                    logging.exception("Dashboard open hook failed (non-fatal)")
            self.event("open", session, scene=init.scene_fname)
            reply = ack(True)
            if init.HasField("passive_irs"):
                reply.sim_ack.passive_irs_configured = True
                reply.sim_ack.passive_irs_paths_configured = (
                    init.passive_irs.HasField("path_mask"))
            if init.passive_objects:
                reply.sim_ack.passive_objects_configured = True
            return reply
        except Exception as error:
            logging.exception("Session initialization failed")
            self.release(env)
            return ack(False, str(error))
        finally:
            np.random.set_state(previous_rng)

    def channel(self, peer, session, request):
        previous_rng = np.random.get_state()
        np.random.set_state(session.rng_state)
        try:
            reply = message_pb2.Wrapper()
            started = self.clock()
            session.env.compute_cfr(request, reply)
            session.env.resource_limits.check(reply.ByteSize(), "reply_bytes")
            if self.dashboard is not None:
                handle = getattr(session.env, "_dashboard", None)
                if handle is not None:
                    # Fail-soft: dashboard errors must never kill the session.
                    # The reply protobuf carries links, positions and raw CFR,
                    # so this also works for isolated-worker sessions whose
                    # SionnaEnv lives in another process.
                    try:
                        handle.note_cfr(request, reply, self.clock() - started)
                    except Exception:
                        logging.exception("Dashboard note_cfr failed (non-fatal)")
            session.requests += 1
            if session.requests == 1:
                self.event("first_cfr", session)
            return reply
        except Exception as error:
            logging.exception("Session channel request failed")
            self.close(peer, "failed")
            return ack(False, str(error))
        finally:
            session.rng_state = np.random.get_state()
            session.last_active = self.clock()
            np.random.set_state(previous_rng)

    def dispatch(self, peer, payload):
        request = message_pb2.Wrapper()
        try:
            request.ParseFromString(payload)
        except DecodeError:
            return ack(False, "Invalid protobuf request")
        operation = request.WhichOneof("msg")
        if operation == "sim_init_msg":
            return self.initialize(peer, request.sim_init_msg)
        if operation not in {"channel_state_request", "sim_close_request", "irs_profile_update"}:
            return ack(False, "Unsupported message")

        session = self.sessions.get(peer)
        if session is None:
            return ack(False, "No active session; send SimInit first")
        if operation == "sim_close_request":
            self.close(peer, "close")
            return ack(True)
        if operation == "irs_profile_update":
            try:
                reply = message_pb2.Wrapper()
                session.env.update_irs_profile(request.irs_profile_update, reply)
                session.last_active = self.clock()
                return reply
            except Exception as error:
                logging.exception("Session IRS profile update failed")
                self.close(peer, "failed")
                return ack(False, str(error))
        return self.channel(peer, session, request.channel_state_request)

    def serve(self, socket):
        """Keep the original REQ envelope and service GPU requests serially."""
        while True:
            with self.lock:
                self.expire()
            if not socket.poll(250, zmq.POLLIN):
                continue
            frames = socket.recv_multipart()
            if len(frames) != 3 or frames[1] != b"":
                logging.warning("Ignoring invalid REQ envelope")
                continue
            peer, delimiter, payload = frames
            with self.lock:
                reply = self.dispatch(peer, payload)
            try:
                socket.send_multipart([peer, delimiter, reply.SerializeToString()], zmq.DONTWAIT)
            except zmq.ZMQError as error:
                if error.errno not in (zmq.EHOSTUNREACH, zmq.EAGAIN):
                    raise
                with self.lock:
                    if peer in self.sessions:
                        self.close(peer, "undeliverable")


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="tcp://127.0.0.1:5556")
    parser.add_argument("--model-folder", default=str(Path(__file__).with_name("models")))
    parser.add_argument("--max-sessions", type=int, default=2)
    parser.add_argument("--idle-timeout", type=float, default=300.0)
    rt = parser.add_mutually_exclusive_group()
    rt.add_argument("--rt-fast", action="store_true")
    rt.add_argument("--rt-mode", type=int, choices=(1, 2, 3),
                    help="Use a numerical RT preset (1=fast, 2=normal, 3=ultra)")
    parser.add_argument("--dashboard", action="store_true",
                        help="Serve the live web dashboard (self-contained UI "
                             "plus JSON/SSE API) for the router sessions")
    parser.add_argument("--dashboard-port", type=int, default=8080,
                        help="HTTP port for --dashboard (default: 8080)")
    execution = parser.add_mutually_exclusive_group()
    execution.add_argument("--isolated-worker", action="store_true",
                           help="Use an isolated RT worker (default for standard RT flags)")
    execution.add_argument("--in-process", action="store_true",
                           help="Run RT in the ROUTER without recovery")
    checkpoints = parser.add_mutually_exclusive_group()
    checkpoints.add_argument("--static-checkpoint", action="store_true")
    checkpoints.add_argument("--mobility-checkpoint", action="store_true",
                             help="Restore mobility state after a worker crash (default)")
    checkpoints.add_argument("--replay", action="store_true",
                             help="Restore a worker by replaying previous requests")
    parser.add_argument("--worker-timeout", type=float, default=30)
    parser.add_argument("--worker-journal-bytes", type=int, default=16 * 1024 * 1024)
    return parser


def resolve_execution_mode(args, parser):
    """Return True when RT runs in an isolated worker.

    ``--dashboard`` is orthogonal to the execution mode: the dashboard hooks
    adapt to the session env (including the isolated-worker proxy), so the
    dashboard no longer forces in-process mode. ``--rt-mode`` is a STARTUP
    flag that configures the in-process server env, so it keeps the ROUTER
    in-process; the isolated worker takes its initial bundle from ``--rt-fast``
    instead. Runtime rt_mode switching (the dashboard's RT-mode buttons) is a
    separate concern and works for BOTH modes — in-process via
    SionnaEnv.set_rt_mode, isolated via IsolatedSession.set_rt_mode over the
    worker control channel — so it is not gated by this startup flag.
    """
    rt_presets = args.rt_mode is not None
    explicit_recovery = args.static_checkpoint or args.mobility_checkpoint or args.replay
    isolated = args.isolated_worker or not (args.in_process or rt_presets)
    if explicit_recovery and not isolated:
        parser.error("Checkpoint and replay modes require an isolated worker")
    if isolated and args.rt_mode is not None:
        parser.error("--isolated-worker does not support the startup --rt-mode flag "
                     "(use --rt-fast for the initial bundle; runtime switching via the "
                     "dashboard RT-mode buttons works for isolated workers)")
    return isolated


def main():
    parser = build_parser()
    args = parser.parse_args()
    if args.max_sessions < 1 or not 0 < args.idle_timeout < float("inf"):
        parser.error("session count and idle timeout must be positive and finite")
    isolated = resolve_execution_mode(args, parser)
    if isolated:
        if not 0 < args.worker_timeout < float("inf") or args.worker_journal_bytes < 1:
            parser.error("worker timeout and journal limit must be positive and finite")
        session_factory = SessionFactory(args.model_folder, args.rt_fast, args.static_checkpoint,
                                         not (args.static_checkpoint or args.replay))

        def factory():
            return IsolatedSession(session_factory, timeout=args.worker_timeout,
                                   max_journal_bytes=args.worker_journal_bytes)
    else:
        from ns3sionna_server import SionnaEnv   # Imports Sionna before Mitsuba.
        import mitsuba

        if mitsuba.variant() != "cuda_ad_mono_polarized":
            parser.error(f"CUDA ray tracing required, got {mitsuba.variant()}")
        print(f"Mitsuba variant: {mitsuba.variant()}", flush=True)

        options = dict(model_folder=args.model_folder, rt_fast=args.rt_fast,
                       default_mode=SionnaEnv.MODE_P2MP, VERBOSE=False)
        if args.rt_mode is not None:
            if not hasattr(SionnaEnv, "set_rt_mode"):
                parser.error("--rt-mode requires RT-preset support (SionnaEnv.set_rt_mode)")
            options["rt_mode"] = args.rt_mode
        factory = lambda: SionnaEnv(**options)
    router = SessionRouter(factory, max_sessions=args.max_sessions,
                           idle_timeout=args.idle_timeout)
    with zmq.Context() as context:
        with context.socket(zmq.ROUTER) as socket:
            socket.setsockopt(zmq.LINGER, 0)
            socket.setsockopt(zmq.ROUTER_MANDATORY, 1)
            socket.bind(args.bind)
            if args.dashboard:
                from dashboard.router import RouterDashboard
                if not isolated and not hasattr(SionnaEnv, "set_rt_mode"):
                    parser.error("--dashboard in in-process mode requires RT-preset "
                                 "support (SionnaEnv.set_rt_mode)")
                # RT-mode runtime control is available for BOTH execution
                # modes: in-process via SionnaEnv.set_rt_mode, isolated via
                # IsolatedSession.set_rt_mode (the "\x02" worker control
                # channel, journaled so a worker restart re-applies it). The
                # startup --rt-mode flag remains in-process-only (see
                # resolve_execution_mode); this is the runtime dashboard path.
                router.dashboard = RouterDashboard(args.bind,
                                                   model_folder=args.model_folder,
                                                   rt_mode_control=True,
                                                   rt_fast=args.rt_fast)
                router.dashboard.start(args.dashboard_port)
            print(f"Sionna ROUTER ready at {args.bind}", flush=True)
            try:
                router.serve(socket)
            except KeyboardInterrupt:
                pass
            finally:
                with router.lock:
                    for peer in list(router.sessions):
                        router.close(peer, "shutdown")
                if router.dashboard is not None:
                    router.dashboard.stop()


if __name__ == "__main__":
    main()
