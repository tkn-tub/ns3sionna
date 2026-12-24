"""Run the real ROUTER with one injected worker exit after computing CFR."""

from dataclasses import dataclass
import os
from pathlib import Path

from common import message_pb2
import ns3sionna_router as router
from rt_worker_session import SessionFactory


@dataclass
class FaultFactory(SessionFactory):
    def __call__(self):
        handle = super().__call__()
        marker = Path(os.environ["NS3SIONNA_TEST_CRASH_MARKER"])

        def dispatch(payload):
            response = handle(payload)
            request = message_pb2.Wrapper.FromString(payload)
            if request.HasField("channel_state_request") and not marker.exists():
                marker.touch(exist_ok=False)
                print(f"Injected worker exit at {request.channel_state_request.time} ns",
                      flush=True)
                os._exit(86)
            return response

        return dispatch


if __name__ == "__main__":
    router.SessionFactory = FaultFactory
    router.main()
