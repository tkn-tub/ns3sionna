"""Compare live CFR protobufs around an injected worker process exit."""

import argparse
from dataclasses import dataclass
import os
from pathlib import Path
import tempfile

import numpy as np

from common import message_pb2
from rt_worker_session import IsolatedSession, SessionFactory


@dataclass
class FaultFactory(SessionFactory):
    marker: Path = None

    def __call__(self):
        handle = super().__call__()

        def dispatch(payload):
            response = handle(payload)
            wrapper = message_pb2.Wrapper.FromString(payload)
            if (wrapper.HasField("channel_state_request")
                    and wrapper.channel_state_request.time == 2_000_000
                    and not self.marker.exists()):
                self.marker.touch()
                os._exit(86)
            return response

        dispatch.restore = handle.restore
        return dispatch


def run(factory, init, *, checkpoint_limit=4096):
    session = IsolatedSession(factory, timeout=120, max_journal_bytes=checkpoint_limit)
    try:
        session.init_simulation_env(init)
        replies = []
        for tick in (1_000_000, 2_000_000, 3_000_000):
            request = message_pb2.ChannelStateRequest(
                time=tick, tx_node=init.nodes[0].id, rx_node=init.nodes[1].id)
            reply = message_pb2.Wrapper()
            session.compute_cfr(request, reply)
            csi = reply.channel_state_response.csi[0]
            assert csi.start_time == tick
            assert len(csi.rx_nodes[0].csi_real) > 0
            replies.append(reply.SerializeToString(deterministic=True))
        return replies, session.worker.restarts
    finally:
        session.release()


def compare_cfr(expected, observed):
    left, right = (message_pb2.Wrapper.FromString(data) for data in (expected, observed))
    peak = 0.0
    for a, b in zip(left.channel_state_response.csi, right.channel_state_response.csi, strict=True):
        for x, y in zip(a.rx_nodes, b.rx_nodes, strict=True):
            for field in ("csi_real", "csi_imag"):
                assert len(getattr(x, field)) == len(getattr(y, field)), field
            real = np.asarray(x.csi_real) - np.asarray(y.csi_real)
            imag = np.asarray(x.csi_imag) - np.asarray(y.csi_imag)
            error = float(np.max(np.hypot(real, imag)))
            assert error <= 1e-6, f"Complex CFR difference {error:.6g} exceeds 1e-6"
            loss_error = abs(x.wb_loss - y.wb_loss)
            assert loss_error <= 1e-6, f"Path loss difference {loss_error:.6g} dB exceeds 1e-6 dB"
            peak = max(peak, error)
            for rx in (x, y):
                for field in ("csi_real", "csi_imag", "wb_loss"):
                    rx.ClearField(field)
    assert left == right, "CFR metadata differs"
    return peak


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("models", type=Path)
    parser.add_argument("configuration", type=Path)
    args = parser.parse_args()
    init = message_pb2.SimInitMessage.FromString(args.configuration.read_bytes())
    init.mode = 1  # P2P without lookahead.
    init.time_evo_model = "position"
    model_folder = str(args.models.resolve())
    control, restarts = run(SessionFactory(model_folder, True, True), init)
    assert restarts == 0
    with tempfile.TemporaryDirectory() as tmp:
        recovered, restarts = run(FaultFactory(model_folder, True, True,
                                               marker=Path(tmp) / "worker-exited"), init)
    assert restarts == 1
    for tick, (expected, observed) in enumerate(zip(control, recovered, strict=True), 1):
        peak = compare_cfr(expected, observed)
        print(f"{tick} ms: maximum complex CFR difference {peak:.3g}")
    print("One worker restart; static checkpoint restored without replaying CFR requests.")


if __name__ == "__main__":
    main()
