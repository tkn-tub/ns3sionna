"""Compare moving RT sessions with and without a single worker exit."""

import argparse
from dataclasses import dataclass
import os
from pathlib import Path
import tempfile

from check_static_checkpoint import compare_cfr, run
from common import message_pb2
from rt_worker_session import SessionFactory


@dataclass
class TracedFactory(SessionFactory):
    trace: Path = None

    def __call__(self):
        handle = super().__call__()

        def dispatch(payload):
            wrapper = message_pb2.Wrapper.FromString(payload)
            response = handle(payload)
            if wrapper.HasField("channel_state_request"):
                tick = wrapper.channel_state_request.time
                with self.trace.open("a") as stream:
                    stream.write(f"{tick}\n")
                if tick == 2_000_000 and self.trace.read_text().count("2000000\n") == 1:
                    os._exit(86)
            return response

        dispatch.restore = handle.restore
        return dispatch


def configuration(mode):
    init = message_pb2.SimInitMessage(
        scene_fname="simple_room/simple_room_open.xml", seed=42, frequency=5210,
        channel_bw=20, fft_size=256, subcarrier_spacing=78125, mode=mode,
        sub_mode=4, fixed_coherence_time_ms=5, time_evo_model="position",
    )
    tx = init.nodes.add(id=0).constant_position_model.position
    tx.x, tx.y, tx.z = 3, 2, 2
    rx = init.nodes.add(id=1).random_walk_model
    rx.position.x, rx.position.y, rx.position.z = 4, 3, 1
    rx.time_value = 1_000_000  # Change direction at each committed test tick.
    rx.speed.constant.value = 4
    rx.direction.uniform.min = -0.3
    rx.direction.uniform.max = 0.3
    return init


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("models", type=Path)
    folder = str(parser.parse_args().models.resolve())
    for mode in (2, 3):
        init = configuration(mode)
        control, restarts = run(SessionFactory(folder, True, mobility_checkpoint=True),
                                init, checkpoint_limit=1 << 20)
        assert restarts == 0
        with tempfile.TemporaryDirectory() as tmp:
            trace = Path(tmp) / "cfr-times"
            recovered, restarts = run(
                TracedFactory(folder, True, mobility_checkpoint=True, trace=trace),
                init, checkpoint_limit=1 << 20)
            ticks = [int(line) for line in trace.read_text().splitlines()]
        assert restarts == 1 and ticks == [1_000_000, 2_000_000, 2_000_000, 3_000_000], ticks
        for expected, observed in zip(control, recovered, strict=True):
            csi = message_pb2.Wrapper.FromString(observed).channel_state_response.csi
            assert len(csi) == (4 if mode == 3 else 1), len(csi)
            error = compare_cfr(expected, observed)
            print(f"mode {mode}, {csi[0].start_time} ns: {len(csi)} snapshots, max CFR error {error:.3g}")
        print(f"mode {mode}: one restart, CFR times {ticks}; no completed CFR replay")


if __name__ == "__main__":
    main()
