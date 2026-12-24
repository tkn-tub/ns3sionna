"""Adapter from the ROUTER session API to an isolated RT worker."""

from dataclasses import dataclass
import pickle

import numpy as np

from common import message_pb2
from mimo_data_contract import ResourceLimits
from rt_worker import CheckpointReply, ReplayWorker


@dataclass
class SessionFactory:
    model_folder: str
    rt_fast: bool
    static_checkpoint: bool = False
    mobility_checkpoint: bool = False

    def __call__(self):
        from ns3sionna_server import SionnaEnv
        import mitsuba

        if mitsuba.variant() != "cuda_ad_mono_polarized":
            raise RuntimeError(f"CUDA ray tracing required, got {mitsuba.variant()}")
        env = SionnaEnv(model_folder=self.model_folder, rt_fast=self.rt_fast,
                        default_mode=SionnaEnv.MODE_P2MP, VERBOSE=False)

        def dispatch(payload):
            request = message_pb2.Wrapper.FromString(payload)
            operation = request.WhichOneof("msg")
            reply = message_pb2.Wrapper()
            if operation == "sim_init_msg":
                init = request.sim_init_msg
                if self.static_checkpoint and (
                    init.mode not in (SionnaEnv.MODE_P2P, SionnaEnv.MODE_P2MP)
                    or init.time_evo_model != "position"
                    or len(init.nodes) < 2
                    or any(not node.HasField("constant_position_model") for node in init.nodes)
                ):
                    raise ValueError("Static checkpoint requires fixed positions and explicit position-based P2P or P2MP")
                if self.mobility_checkpoint and (
                    init.mode not in (-1, SionnaEnv.MODE_P2P, SionnaEnv.MODE_P2MP, SionnaEnv.MODE_P2MP_LAH)
                    or init.time_evo_model != "position"
                ):
                    raise ValueError("Mobility checkpoint requires position-based P2P, P2MP or lookahead")
                success, detail = env.init_simulation_env(init)
                if not success:
                    raise RuntimeError(detail)
                reply.sim_ack.no_error = True
            elif operation == "channel_state_request":
                env.compute_cfr(request.channel_state_request, reply)
                env.resource_limits.check(reply.ByteSize(), "reply_bytes")
                if self.mobility_checkpoint:
                    # Only trusted local worker/supervisor IPC carries this state.
                    state = pickle.dumps((env.sim_time, env.node_info, np.random.get_state()),
                                         protocol=pickle.HIGHEST_PROTOCOL)
                    return CheckpointReply(reply.SerializeToString(), state)
            else:
                raise ValueError(f"Unsupported worker operation: {operation}")
            return reply.SerializeToString()

        def restore(state):
            env.sim_time, env.node_info, rng_state = pickle.loads(state)
            np.random.set_state(rng_state)

        dispatch.restore = restore
        # Report the measured RT backend to the supervisor's startup handshake
        # so the dashboard can show GPU/CPU without guessing (design rule:
        # only generically known / measured values). env.rt_backend / env.uses_gpu
        # come from the worker's Mitsuba variant (ns3sionna_server.SionnaEnv).
        dispatch.backend = {"rt_backend": getattr(env, "rt_backend", None),
                            "uses_gpu": getattr(env, "uses_gpu", None)}
        return dispatch


class IsolatedSession:
    def __init__(self, factory, *, timeout, max_journal_bytes):
        self.resource_limits = ResourceLimits()
        self.checkpoint_only = factory.static_checkpoint or factory.mobility_checkpoint
        self.worker = ReplayWorker(factory, timeout=timeout, max_journal_bytes=max_journal_bytes)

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
        self.worker.request(request.SerializeToString())
        return True, ""

    def compute_cfr(self, request, reply):
        wrapper = message_pb2.Wrapper()
        wrapper.channel_state_request.CopyFrom(request)
        reply.ParseFromString(self.worker.request(
            wrapper.SerializeToString(), remember=not self.checkpoint_only))

    def release(self):
        self.worker.close()
