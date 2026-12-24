"""Fault-injecting ROUTER for the native Munich mobility example."""

from dataclasses import dataclass
import json
import os
from pathlib import Path

from common import message_pb2
import ns3sionna_router as router
from rt_worker_session import SessionFactory


@dataclass
class TracedFactory(SessionFactory):
    def __call__(self):
        handle = super().__call__()
        trace = Path("worker-cfr.jsonl")

        def dispatch(payload):
            wrapper = message_pb2.Wrapper.FromString(payload)
            if wrapper.HasField("sim_init_msg"):
                init = wrapper.sim_init_msg
                if init.mode != 3 or not any(
                    node.HasField("random_walk_model") for node in init.nodes
                ):
                    raise ValueError("This test requires native lookahead and a moving node")
                if init.sub_mode == -1:
                    # Replace the Munich client's server-default sentinel.
                    init.sub_mode = 4
                return handle(wrapper.SerializeToString())
            response = handle(payload)
            request = wrapper.channel_state_request
            reply = message_pb2.Wrapper.FromString(response.payload)
            csi = reply.channel_state_response.csi
            prior = ([json.loads(line) for line in trace.read_text().splitlines()]
                     if trace.exists() else [])
            inject = (len(csi) == 4 and any(row["forecasts"] == 4 for row in prior)
                      and not any(row["injected"] for row in prior))
            record = dict(pid=os.getpid(), time=request.time, tx=request.tx_node,
                          rx=request.rx_node, forecasts=len(csi), injected=inject)
            with trace.open("a") as stream:
                stream.write(json.dumps(record) + "\n")
            if inject:
                os._exit(86)
            return response

        dispatch.restore = handle.restore
        return dispatch


if __name__ == "__main__":
    router.SessionFactory = TracedFactory
    router.main()
