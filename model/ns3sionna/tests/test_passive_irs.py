import unittest
from pathlib import Path

import numpy as np

from common.message_pb2 import ChannelStateRequest, PassiveIrsConfig, SimInitMessage, Wrapper
from irs_wall import SpecularIrsWall
from mimo_data_contract import normalize_link_cfr
from passive_irs import PassiveIrs, SPEED_OF_LIGHT, combine_siso_channel, visible_cells


def open_segments(endpoint, centers):
    return np.ones(len(centers), dtype=bool)


class PassiveIrsTest(unittest.TestCase):
    def test_one_cell_absolute_path_and_irs_only_cfr(self):
        panel = PassiveIrs(PassiveIrsConfig(
            rows=1, columns=1, row_pitch_m=0.1, column_pitch_m=0.2,
            phase_rad=[np.pi / 2], reflection_efficiency=0.25))
        coefficients, delays = panel.paths([2, 0, 0], [3, 0, 0], open_segments)
        amplitude = 0.5 * 0.02 / (4 * np.pi * 2 * 3)
        np.testing.assert_allclose(coefficients, [1j * amplitude])
        np.testing.assert_allclose(delays, [5 / SPEED_OF_LIGHT], rtol=1e-14, atol=0)
        offsets = np.array([-1e6, 0, 1e6])
        carrier = 5.21e9
        valid, response = combine_siso_channel(
            np.zeros(3), [-1], offsets, carrier, coefficients, delays)
        np.testing.assert_array_equal(valid, delays)
        np.testing.assert_allclose(response, coefficients[0])
        loss, normalized = normalize_link_cfr(response[None, None, :])
        self.assertAlmostEqual(loss, -20 * np.log10(amplitude))
        np.testing.assert_allclose(np.abs(normalized), 1)

    def test_front_side_pose_and_independent_blockage(self):
        config = PassiveIrsConfig(
            x_m=1, y_m=2, z_m=3, rows=2, columns=2, row_pitch_m=0.1,
            column_pitch_m=0.2, phase_rad=[0] * 4, reflection_efficiency=1)
        panel = PassiveIrs(config)
        np.testing.assert_allclose(panel.centers,
                                  [[1, 1.9, 2.95], [1, 2.1, 2.95],
                                   [1, 1.9, 3.05], [1, 2.1, 3.05]])
        tx, rx = [2, 2, 3], [3, 2, 3]
        self.assertEqual(len(panel.paths(tx, rx, open_segments)[0]), 4)
        for blocker in (tx, rx):
            def blocked(endpoint, centers):
                return np.full(len(centers), endpoint != blocker, dtype=bool)

            self.assertEqual(len(panel.paths(tx, rx, blocked)[0]), 0)
        config.azimuth_deg = 180
        self.assertEqual(len(PassiveIrs(config).paths(tx, rx, open_segments)[0]), 0)
        config.azimuth_deg = 0
        config.elevation_deg = 90
        np.testing.assert_allclose(PassiveIrs(config).normal, [0, 0, 1], atol=1e-15)

    def test_quantized_focus_uses_one_profile_for_all_subcarriers(self):
        config = PassiveIrsConfig(rows=1, columns=8, row_pitch_m=0.025,
                                  column_pitch_m=0.025, phase_rad=[0] * 8,
                                  reflection_efficiency=1)
        tx, rx = [0.2, -0.15, 0], [0.4, 0.3, 0]
        carrier = 5.21e9
        coefficients, delays = PassiveIrs(config).paths(tx, rx, open_segments)
        ideal_phase = np.mod(2 * np.pi * carrier * delays, 2 * np.pi)
        config.phase_rad[:] = ideal_phase
        focused, _ = PassiveIrs(config).paths(tx, rx, open_segments)
        config.phase_rad[:] = np.pi * np.round(ideal_phase / np.pi)
        quantized, _ = PassiveIrs(config).paths(tx, rx, open_segments)
        offsets = np.array([0, 20e6])
        _, h_focused = combine_siso_channel(np.zeros(2), [], offsets, carrier, focused, delays)
        _, h_quantized = combine_siso_channel(np.zeros(2), [], offsets, carrier, quantized, delays)
        self.assertAlmostEqual(abs(h_focused[0]), np.sum(coefficients.real), places=13)
        self.assertLess(abs(h_quantized[0]), abs(h_focused[0]))
        self.assertLess(abs(h_focused[1]), abs(h_focused[0]))

    def test_two_paths_add_coherently_before_normalization(self):
        carrier = 5e9
        offsets = np.array([0.0, 5e6])
        first, second = 10e-9, 30e-9
        h_rt = np.ones(2, dtype=complex)
        positive = combine_siso_channel(h_rt, [first], offsets, carrier,
                                        np.array([1]), np.array([second]))[1]
        negative = combine_siso_channel(h_rt, [first], offsets, carrier,
                                        np.array([-1]), np.array([second]))[1]
        self.assertAlmostEqual(abs(positive[0]), 2)
        self.assertAlmostEqual(abs(negative[0]), 0)
        self.assertGreater(abs(negative[1]), 0.5)

    def test_mimo_irs_reciprocity_uses_a_transpose_with_one_delay_origin(self):
        panel = PassiveIrs(PassiveIrsConfig(
            rows=1, columns=3, row_pitch_m=0.025, column_pitch_m=0.025,
            phase_rad=[0.0, 0.7, -0.5], reflection_efficiency=0.8))
        tx = np.array([[1.0, 0.1, 0.0], [1.0, 0.15, 0.0]])
        rx = np.array([[2.0, -0.3, 0.1], [2.05, -0.35, 0.1], [2.1, -0.4, 0.1]])
        offsets = np.array([-10e6, 0, 10e6])
        delays, forward = panel.combine_channel(np.zeros((3, 2, 3)), [], offsets, 5.21e9,
                                                tx, rx, open_segments)
        reverse_delays, reverse = panel.combine_channel(np.zeros((2, 3, 3)), [], offsets, 5.21e9,
                                                        rx, tx, open_segments)
        np.testing.assert_array_equal(reverse_delays, delays)
        np.testing.assert_allclose(reverse, forward.transpose(1, 0, 2), rtol=1e-13, atol=1e-15)
        self.assertGreater(np.linalg.matrix_rank(forward[:, :, 1]), 1)

    def test_sionna_phase_reference_moves_only_if_irs_arrives_first(self):
        offsets = np.array([0.0, 10e6])
        carrier = 5.21e9
        h_rt = np.array([1 - 2j, 2 + 1j], dtype=complex)
        rt_delay, irs_delay = 30e-9, 20e-9
        _, invisible = combine_siso_channel(h_rt, [rt_delay], offsets, carrier,
                                            np.array([]), np.array([]))
        np.testing.assert_array_equal(invisible, h_rt)
        _, earlier = combine_siso_channel(h_rt, [rt_delay], offsets, carrier,
                                          np.array([0.5j]), np.array([irs_delay]))
        np.testing.assert_allclose(earlier, 0.5j + h_rt * np.exp(
            -2j * np.pi * (carrier + offsets) * (rt_delay - irs_delay)))

    def test_rejects_mismatched_profile_and_active_efficiency(self):
        panel = PassiveIrsConfig(rows=1, columns=2, row_pitch_m=0.025, column_pitch_m=0.025)
        with self.assertRaisesRegex(ValueError, "one phase per cell"):
            PassiveIrs(panel)
        panel.phase_rad.extend([0, 0])
        panel.reflection_efficiency = 1.1
        with self.assertRaisesRegex(ValueError, "efficiency"):
            PassiveIrs(panel)

    def test_mitsuba_visibility_stops_at_cell(self):
        import sionna.rt  # Selects a Mitsuba backend.
        import mitsuba as mi

        scene = mi.load_dict({"type": "scene", "screen": {"type": "rectangle"}})
        cells = np.array([[0, 0, 1], [3, 0, 1], [0, 0, -0.5], [0, 0, 0]])
        np.testing.assert_array_equal(visible_cells(scene, [0, 0, -1], cells),
                                      [False, True, True, True])

    def test_single_cell_wall_geometry_and_selective_clipping(self):
        cell = np.array([[0.0, 0.0, 1.5]])
        tx = np.array([2.0, -1.0, 1.5])
        rx = np.array([3.0, 0.5, 1.5])
        normal = np.array([1.0, 0.0, 0.0])
        config = PassiveIrsConfig.Wall(x_m=2.25, y_m=2, z_m=1.5, azimuth_deg=-90,
                                       width_m=4, height_m=3, reflection_real=0.5)

        def trace(port, expected_x, expected_length, wall_config=config):
            hits = []

            def visibility(start, end):
                start, end = np.broadcast_arrays(start, end)
                probes = (start[:, 1] < 2) & (end[:, 1] > 2)
                hits.extend((start[probes] + end[probes]) / 2)
                return ~probes

            indices, lengths, cosines = SpecularIrsWall(wall_config).trace(
                port, cell, normal, visibility, 1e-5)
            if expected_x is None:
                self.assertEqual(indices.size, 0)
            else:
                np.testing.assert_array_equal(indices, [0])
                np.testing.assert_allclose(hits, [[expected_x, 2, 1.5]], rtol=0, atol=1e-12)
                np.testing.assert_allclose(lengths, [expected_length], rtol=0, atol=1e-12)
                np.testing.assert_allclose(cosines, [port[0] / expected_length], rtol=0, atol=1e-12)

        trace(tx, 0.8, np.sqrt(29))
        trace(rx, 12 / 7, np.sqrt(21.25))
        config.x_m, config.width_m = 0.75, 0.5
        trace(tx, 0.8, np.sqrt(29))
        trace(rx, None, None)
        config.x_m = 1.75
        trace(tx, None, None)
        trace(rx, 12 / 7, np.sqrt(21.25))

    def test_declared_wall_needs_scene_geometry_and_passive_coefficient(self):
        config = PassiveIrsConfig.Wall(y_m=2, azimuth_deg=-90, width_m=10, height_m=10,
                                       reflection_real=0.5, reflection_imag=-0.3)
        port = np.array([2.0, -1.0, 1.5])
        cell = np.array([[0.0, 0.0, 1.5]])
        normal = np.array([1.0, 0.0, 0.0])
        indices, _, _ = SpecularIrsWall(config).trace(port, cell, normal, open_segments, 1e-5)
        self.assertEqual(indices.size, 0)
        config.reflection_real = 1
        with self.assertRaisesRegex(ValueError, "reflection coefficient"):
            SpecularIrsWall(config)

    def test_server_returns_irs_only_link_in_existing_cfr_contract(self):
        from ns3sionna_server import SionnaEnv

        init = SimInitMessage(scene_fname="simple_room/simple_room.xml", seed=1,
                              frequency=5210, channel_bw=20, fft_size=256,
                              subcarrier_spacing=78125, mode=SionnaEnv.MODE_P2P,
                              time_evo_model="position", fixed_coherence_time_ms=10)
        for array in (init.tx_array, init.rx_array):
            array.num_rows = array.num_cols = 1
            array.vertical_spacing = array.horizontal_spacing = 0.5
            array.pattern = "iso"
            array.polarization = "V"
        for node_id, x in enumerate((1.1, 2.1)):
            node = init.nodes.add(id=node_id)
            pos = node.constant_position_model.position
            pos.x, pos.y, pos.z = x, 2, 1
            node.orientation.SetInParent()
        init.passive_irs.CopyFrom(PassiveIrsConfig(
            x_m=0.1, y_m=2, z_m=1, rows=1, columns=1,
            row_pitch_m=0.025, column_pitch_m=0.025, phase_rad=[0], reflection_efficiency=1))

        model_folder = Path(__file__).resolve().parents[1] / "models"
        env = SionnaEnv(model_folder=model_folder, rt_fast=True, VERBOSE=False)
        try:
            ok, detail = env.init_simulation_env(init)
            self.assertTrue(ok, detail)
            # Keep actual scene visibility and disable the independent environment paths.
            env.rt_los = env.rt_specular_reflection = env.rt_refraction = False
            env.rt_samples_per_src = 16
            reply = Wrapper()
            env.compute_cfr(ChannelStateRequest(tx_node=0, rx_node=1, time=1), reply)
            channel = reply.channel_state_response.csi[0].rx_nodes[0]
            self.assertEqual(channel.delay, round(3e9 / SPEED_OF_LIGHT))
            self.assertAlmostEqual(channel.wb_loss, -20 * np.log10(0.025**2 / (8 * np.pi)))
            h = np.asarray(channel.csi_real) + 1j * np.asarray(channel.csi_imag)
            np.testing.assert_allclose(h, 1)
        finally:
            env.release()


if __name__ == "__main__":
    unittest.main()
