"""Adapter from the ROUTER session API to an isolated RT worker."""

from dataclasses import dataclass, replace
import json
import pickle
from threading import RLock

import numpy as np

from common import message_pb2
from mimo_data_contract import ResourceLimits
from rt_worker import CheckpointReply, ReplayWorker, WorkerUnavailable


# RT/mobility config attributes reported to the supervisor's startup handshake.
# Mirrors dashboard.router._REPORTED_RT_MOBILITY_ATTRS (router and worker live
# in the same tree; keep the lists in sync). These are set in SionnaEnv.__init__
# and carried once by the one-shot startup handshake.
#
# rt_mode is the INITIAL bundle (1=fast / 2=normal / 3=ultra) chosen at init from
# --rt_fast (or an explicit rt_mode). The phase-3 control channel (ReplayWorker.control,
# "\x02" prefix) can switch the ACTIVE bundle between CSI requests; IsolatedSession.
# set_rt_mode mirrors the acked value locally and journals the command, so a worker
# restart re-applies it. The handshake still reports the INITIAL value — after a
# runtime switch the dashboard's live view is updated from the setter's ack.
#
# Reported via getattr(..., None) so an old env copy missing one (e.g.
# rt_max_num_paths_per_src, which older env copies may lack) degrades to None ->
# the dashboard shows "—", never a fabricated value.
_WORKER_REPORTED_CONFIG_ATTRS = (
    "rt_mode",
    "rt_max_depth", "rt_samples_per_src", "rt_max_parallel_links",
    "rt_max_num_paths_per_src",
    "rt_los", "rt_specular_reflection", "rt_diffuse_reflection",
    "rt_refraction", "rt_diffraction", "rt_edge_diffraction",
    "rt_diffraction_lit_region", "rt_synthetic_array",
    "mobility_bbox_enabled", "mobility_bbox_margin",
    "mobility_history_limit", "equidistant_walk_steps",
)


@dataclass
class SessionFactory:
    model_folder: str
    rt_fast: bool
    static_checkpoint: bool = False
    mobility_checkpoint: bool | None = False
    rt_mode: int | None = None
    rt_samples_per_src: int | None = None
    rt_max_depth: int | None = None

    def __call__(self):
        from ns3sionna_server import SionnaEnv
        env = SionnaEnv(model_folder=self.model_folder, rt_fast=self.rt_fast,
                        default_mode=SionnaEnv.MODE_P2MP, VERBOSE=False, rt_mode=self.rt_mode,
                        rt_samples_per_src=self.rt_samples_per_src, rt_max_depth=self.rt_max_depth)
        return self._dispatch_for_env(env)

    def _dispatch_for_env(self, env):
        def checkpoint(reply):
            # Only trusted local worker/supervisor IPC carries this state.
            update = env.last_irs_update
            profile = None if update is None else (update.SerializeToString(), env.passive_irs.phases)
            passive_state = env.passive_object_checkpoint() if env.passive_objects else None
            state = pickle.dumps((env.sim_time, env.node_info, np.random.get_state(), profile, passive_state),
                                 protocol=pickle.HIGHEST_PROTOCOL)
            return CheckpointReply(reply.SerializeToString(), state)

        def dispatch(payload, recovering_checkpoint=False):
            request = message_pb2.Wrapper.FromString(payload)
            operation = request.WhichOneof("msg")
            reply = message_pb2.Wrapper()
            if operation == "sim_init_msg":
                init = request.sim_init_msg
                if init.passive_objects and not self.mobility_checkpoint:
                    raise ValueError("Passive objects require mobility checkpoint recovery")
                if self.static_checkpoint and (
                    init.mode not in (env.MODE_P2P, env.MODE_P2MP)
                    or init.time_evo_model != "position"
                    or len(init.nodes) < 2
                    or any(not node.HasField("constant_position_model") for node in init.nodes)
                ):
                    raise ValueError("Static checkpoint requires fixed positions and explicit position-based P2P or P2MP")
                if self.mobility_checkpoint and (
                    init.mode not in (-1, env.MODE_P2P, env.MODE_P2MP, env.MODE_P2MP_LAH)
                    or init.time_evo_model != "position"
                ):
                    raise ValueError("Mobility checkpoint requires position-based P2P, P2MP or lookahead")
                env.resume_passive_ground_truth = recovering_checkpoint
                success, detail = env.init_simulation_env(init)
                if not success:
                    raise RuntimeError(detail)
                reply.sim_ack.no_error = True
            elif operation == "channel_state_request":
                try:
                    env.compute_cfr(request.channel_state_request, reply)
                except RuntimeError as error:
                    message = str(error).lower()
                    if any(token in message for token in ("optix", "cuda_error", "cuda error", "jit_cuda")):
                        raise WorkerUnavailable(str(error)) from error
                    raise
                env.resource_limits.check(reply.ByteSize(), "reply_bytes")
                if self.mobility_checkpoint:
                    return checkpoint(reply)
            elif operation == "irs_profile_update":
                env.update_irs_profile(request.irs_profile_update, reply)
                if ((self.static_checkpoint or self.mobility_checkpoint)
                        and not reply.irs_profile_update_ack.error_msg):
                    return checkpoint(reply)
            else:
                raise ValueError(f"Unsupported worker operation: {operation}")
            return reply.SerializeToString()

        def restore(state):
            env.sim_time, env.node_info, rng_state, profile, passive_state = pickle.loads(state)
            if passive_state is not None:
                env.restore_passive_object_checkpoint(passive_state)
            if profile is not None:
                env.restore_irs_profile(*profile)
            np.random.set_state(rng_state)

        def control(payload):
            # "\x02" control command (rt_worker._serve): JSON {"mode": N}.
            # Applies the RT preset bundle at runtime (SionnaEnv.set_rt_mode,
            # strict validation) and acks with the effective preset. Errors
            # become an error ack instead of an exception: a raised error in
            # _serve turns into (False, ...), which ReplayWorker treats as a
            # session-poisoning rejection — a bad dashboard value must not
            # restart the worker. The ack carries the worker's own preset
            # (name + bundle), so the supervisor never fabricates a label.
            try:
                mode = json.loads(payload)["mode"]
                preset = env.set_rt_mode(mode)
                return json.dumps({"ok": True, "mode": mode,
                                   "preset": preset}).encode()
            except Exception as error:
                return json.dumps({"ok": False, "error": str(error)}).encode()

        dispatch.restore = restore
        dispatch.replay_checkpoint_input = lambda payload: dispatch(payload, recovering_checkpoint=True)
        dispatch.control = control
        # Report the measured RT backend AND the RT/mobility config to the
        # supervisor's startup handshake so the dashboard shows real values
        # instead of "—" (design rule: only generically known / measured
        # values). env.rt_backend / env.uses_gpu come from the worker's Mitsuba
        # variant; the config bundle from SionnaEnv.__init__ (rt_mode, depth,
        # samples, parallel links, render flags, mobility bbox / history limit).
        # The handshake carries the INITIAL values; the control channel (above)
        # switches the bundle at runtime and IsolatedSession mirrors the acked
        # rt_mode for the dashboard's live view.
        dispatch.backend = {
            "rt_backend": getattr(env, "rt_backend", None),
            "uses_gpu": getattr(env, "uses_gpu", None),
            "config": {attr: getattr(env, attr, None)
                       for attr in _WORKER_REPORTED_CONFIG_ATTRS},
        }
        return dispatch


class IsolatedSession:
    def __init__(self, factory, *, timeout, max_journal_bytes):
        self.resource_limits = ResourceLimits()
        self.checkpoint_only = factory.static_checkpoint or factory.mobility_checkpoint
        self.worker = ReplayWorker(factory, timeout=timeout, max_journal_bytes=max_journal_bytes)
        # Serializes every exchange with THIS session's worker (init /
        # compute_cfr / set_rt_mode). Each IsolatedSession owns its own
        # ReplayWorker (the per-session factory spawns a fresh worker
        # process), and the worker pipe is strictly request/response, so the
        # exchanges must not interleave. CSI requests run on the router thread
        # under SessionManager.lock; the dashboard setter runs on the HTTP
        # thread and does NOT hold that lock. This session lock is what
        # serializes the two on the shared pipe. Lock order: the router thread
        # takes this lock WHILE holding SessionManager.lock; the setter takes
        # only this lock (after releasing the dashboard lock, see
        # RouterDashboard._rt_mode_setter). Nothing takes them in the reverse
        # order, so there is no deadlock cycle — the setter's worker.control is
        # fast (a mode number, no GPU) and the worker services it independently
        # of the router lock.
        self._lock = RLock()
        # Local mirror of the worker's ACTIVE rt_mode: None until the startup
        # handshake / first init, then the initial bundle from the worker's
        # config report, updated on every acked control switch. The dashboard
        # reads it for the live view; the worker itself stays the source of
        # truth (the mirror only exists because the handshake is one-shot).
        self.rt_mode = None

    @property
    def backend(self):
        """RT backend report from the worker handshake (None until first start).

        Populated by the worker's startup handshake (see rt_worker._serve); the
        dashboard reads it via RouterDashboard.opened to surface the measured
        GPU/CPU ray-tracing backend. Available after the first request (which
        lazily starts the worker), i.e. once init_simulation_env succeeded.
        """
        return self.worker.backend

    def init_simulation_env(self, init):
        request = message_pb2.Wrapper()
        request.sim_init_msg.CopyFrom(init)
        with self._lock:
            if self.worker.factory.mobility_checkpoint is None:
                # SimInit mode values: -1 selects the default P2MP, 1–3 are
                # P2P, P2MP and lookahead. Other sessions use request replay.
                self.checkpoint_only = init.time_evo_model == "position" and init.mode in (-1, 1, 2, 3)
                self.worker.factory = replace(self.worker.factory,
                                              mobility_checkpoint=self.checkpoint_only)
            self.worker.request(request.SerializeToString())
        return True, ""

    def compute_cfr(self, request, reply):
        wrapper = message_pb2.Wrapper()
        wrapper.channel_state_request.CopyFrom(request)
        # Holds the session lock across the (GPU-length) worker exchange so a
        # concurrent dashboard set_rt_mode cannot interleave on the pipe; the
        # router already serializes CSI requests via SessionManager.lock, this
        # adds the control channel to the same critical section.
        with self._lock:
            reply.ParseFromString(self.worker.request(
                wrapper.SerializeToString(), remember=not self.checkpoint_only))

    def set_rt_mode(self, mode):
        """Switch the worker's RT parameter bundle at runtime (control channel).

        Sends a ``\\x02`` control command; the worker applies
        ``SionnaEnv.set_rt_mode`` (strict validation) and acks with the
        effective preset. The command is journaled (ReplayWorker.control), so
        a worker crash re-applies it after journal replay — rt_mode survives a
        restart (the checkpoint restore that follows the replay never carries
        rt_mode). On the ack the local mirror is updated so the dashboard's
        live view shows the ACTIVE bundle instead of the initial one from the
        startup handshake. Returns the worker's acked preset dict (name +
        bundle) — the confirmation the dashboard control endpoint renders.

        An invalid mode is rejected by the worker as an error ack and raised
        here as RuntimeError WITHOUT touching the mirror or the journal; the
        session stays usable (the worker never saw a state change).
        """
        with self._lock:
            reply = json.loads(self.worker.control(
                json.dumps({"mode": mode}).encode()))
            if not reply.get("ok"):
                raise RuntimeError(reply.get("error") or
                                   "worker rejected the rt_mode control command")
            self.rt_mode = reply["mode"]
            return reply["preset"]

    def update_irs_profile(self, update, reply):
        wrapper = message_pb2.Wrapper()
        wrapper.irs_profile_update.CopyFrom(update)
        with self._lock:
            reply.ParseFromString(self.worker.request(
                wrapper.SerializeToString(), remember=not self.checkpoint_only))

    def release(self):
        self.worker.close()
