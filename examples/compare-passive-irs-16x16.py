"""Compare static IRS profiles through the ns3sionna server channel contract."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from common.message_pb2 import ChannelStateRequest, PassiveIrsConfig, SimInitMessage, Wrapper
from ns3sionna_server import SionnaEnv
from passive_irs import PassiveIrs, SPEED_OF_LIGHT, visible_cells


CARRIER_MHZ = 5210
TX = np.array([1.0, 1.5, 1.0])
RX = np.array([2.0, 2.5, 1.0])
MODEL_FOLDER = Path(__file__).resolve().parents[1] / "model" / "ns3sionna" / "models"


def make_initialization(panel=None):
    init = SimInitMessage(scene_fname="simple_room/simple_room.xml", seed=1,
                          frequency=CARRIER_MHZ, channel_bw=20, fft_size=256,
                          subcarrier_spacing=78125, mode=SionnaEnv.MODE_P2P,
                          time_evo_model="position", fixed_coherence_time_ms=10)
    for array in (init.tx_array, init.rx_array):
        array.num_rows = array.num_cols = 1
        array.vertical_spacing = array.horizontal_spacing = 0.5
        array.pattern = "iso"
        array.polarization = "V"
    for node_id, position in enumerate((TX, RX)):
        node = init.nodes.add(id=node_id)
        pos = node.constant_position_model.position
        pos.x, pos.y, pos.z = position
        node.orientation.SetInParent()
    if panel is not None:
        init.passive_irs.CopyFrom(panel)
    return init


def measure(panel=None):
    env = SionnaEnv(model_folder=MODEL_FOLDER, rt_fast=True, VERBOSE=False)
    try:
        ok, detail = env.init_simulation_env(make_initialization(panel))
        if not ok:
            raise RuntimeError(detail)
        reply = Wrapper()
        env.compute_cfr(ChannelStateRequest(tx_node=0, rx_node=1, time=1), reply)
        channel = reply.channel_state_response.csi[0].rx_nodes[0]
        normalized = np.asarray(channel.csi_real) + 1j * np.asarray(channel.csi_imag)
        absolute_gain = normalized * 10 ** (-channel.wb_loss / 20)
        if panel is None:
            visible_delays = np.array([])
        else:
            def unobstructed(endpoint, centers):
                return visible_cells(env.scene.mi_scene, endpoint, centers)

            _, visible_delays = env.passive_irs.paths(TX, RX, unobstructed)
        return channel.delay, channel.wb_loss, np.asarray(channel.frequencies), absolute_gain, visible_delays
    finally:
        env.release()


def mean_power_db(response):
    return float(10 * np.log10(np.mean(np.abs(response) ** 2)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="CSV for the per-tone CFRs")
    parser.add_argument("--optimize-offset", action="store_true",
                        help="Add a focused profile with the best common phase offset")
    args = parser.parse_args()

    uniform = PassiveIrsConfig(x_m=0.1, y_m=2.0, z_m=1.0, rows=16, columns=16,
                               row_pitch_m=0.025, column_pitch_m=0.025,
                               reflection_efficiency=0.8, phase_rad=[0.0] * 256)
    focused = PassiveIrsConfig()
    focused.CopyFrom(uniform)
    focused.phase_rad[:] = PassiveIrs(uniform).focus_phases(TX, RX, CARRIER_MHZ * 1e6)

    first_ns, base_loss, tones, baseline, _ = measure()
    channels = {"without_irs": baseline}
    results = {"without_irs": {"delay_ns": first_ns, "wideband_loss_db": base_loss}}
    direct_delay = np.linalg.norm(TX - RX) / SPEED_OF_LIGHT

    def record(label, panel):
        delay_ns, loss, run_tones, response, visible_delays = measure(panel)
        np.testing.assert_array_equal(run_tones, tones)
        # A visible direct arrival is earlier than the IRS in this scene. The
        # measured CFRs then share Sionna's time and phase reference.
        if (first_ns != round(direct_delay * 1e9) or delay_ns != first_ns
                or not visible_delays.size or visible_delays.min() <= direct_delay):
            raise RuntimeError("The direct arrival must set the time reference in every case")
        channels[label] = response
        results[label] = {
            "delay_ns": delay_ns, "wideband_loss_db": loss,
            "channel_gain_vs_baseline_db": base_loss - loss,
            "irs_only_gain_db": mean_power_db(response - baseline),
            "visible_cells": int(visible_delays.size),
        }
        return response

    record("uniform", uniform)
    focused_irs = record("focused", focused) - baseline
    if args.optimize_offset:
        # All tones get equal weight. Rotate the cross term onto the positive real axis.
        overlap = np.vdot(baseline, focused_irs)
        offset = -float(np.angle(overlap)) if overlap else 0.0
        optimized = PassiveIrsConfig()
        optimized.CopyFrom(focused)
        optimized.phase_rad[:] = np.remainder(np.asarray(focused.phase_rad) + offset, 2 * np.pi)
        measured = record("focused_optimized", optimized)
        predicted = baseline + np.exp(1j * offset) * focused_irs
        np.testing.assert_allclose(measured, predicted, rtol=2e-6, atol=1e-10)
        results["focused_optimized"].update({
            "phase_offset_rad": offset,
            "phase_offset_deg": float(np.rad2deg(offset)),
            "gain_vs_focused_db": results["focused"]["wideband_loss_db"]
            - results["focused_optimized"]["wideband_loss_db"],
            "predicted_wideband_loss_db": -mean_power_db(predicted),
        })

    with args.output.open("w", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(["offset_hz", *(f"{case}_{part}" for case in channels
                                         for part in ("real", "imag"))])
        for index, frequency in enumerate(tones):
            writer.writerow([frequency, *(component for response in channels.values()
                                           for component in (response[index].real,
                                                             response[index].imag))])
    print(json.dumps(results, indent=2))
    if results["focused"]["irs_only_gain_db"] <= results["uniform"]["irs_only_gain_db"]:
        raise RuntimeError("Focusing did not increase the isolated IRS contribution")


if __name__ == "__main__":
    main()
