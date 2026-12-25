"""CPU-only tests for the LAH look-ahead index-limit clamp.

The deterministic candidate generator (sionna.rt sb_deterministic) allocates
``max_depth * samples_per_src * num_sources * num_targets`` entries; CUDA
backends cannot index arrays beyond 2^32. The server clamps the effective
look-ahead depth instead of letting the worker reject the request (which
tears the session down and aborts the ns-3 client). These tests cover the
clamp arithmetic (pure function, injectable limit), the per-session warning,
``sub_mode`` immutability, restore-after-switch-back, the typed backstop,
and the wiring through the full mode-3 LAH path with a frozen path fixture
(on CPU the PathSolver is mocked, so no GPU is needed).
"""
import io
import unittest
from contextlib import ExitStack, redirect_stdout
from unittest.mock import patch

import numpy as np

from common import message_pb2
from mobility import ConstantMobility, RandomWalkMobility
from mimo_data_contract import RX_ARRAY_DEFAULTS, TX_ARRAY_DEFAULTS
import ns3sionna_server as server
from test_lookahead_storage import _Radio, _Scene, _Paths

ULTRA = (3 * 10 ** 6, 7)    # rt_samples_per_src, rt_max_depth of preset 3
NORMAL = (10 ** 6, 5)       # preset 2
FAST = (10 ** 6, 3)         # preset 1


class ClampMathTest(unittest.TestCase):
    """Pure arithmetic of clamp_lookahead_depth (no env, no GPU)."""

    def test_ultra_clamps_256_states_to_204(self):
        # The Munich demo case: sub_mode 256, 1 receiver, preset ultra.
        # 204 is the exact floor: 204 * 3e6 * 7 <= 2^32 < 205 * 3e6 * 7.
        self.assertEqual(server.clamp_lookahead_depth(256, 1, *ULTRA), (204, True))
        self.assertLessEqual(204 * 3 * 10 ** 6 * 7, 2 ** 32)
        self.assertGreater(205 * 3 * 10 ** 6 * 7, 2 ** 32)

    def test_normal_and_fast_presets_leave_256_unchanged(self):
        for samples, depth in (NORMAL, FAST):
            self.assertEqual(server.clamp_lookahead_depth(256, 1, samples, depth),
                             (256, False))

    def test_multi_receiver_clamps_by_total_states(self):
        # Budget is on total states (depth x receivers): ultra fits 204, so
        # 2 receivers get depth 102; 100 * 2 = 200 states still fit unchanged.
        self.assertEqual(server.clamp_lookahead_depth(128, 2, *ULTRA), (102, True))
        self.assertEqual(server.clamp_lookahead_depth(100, 2, *ULTRA), (100, False))

    def test_injected_limit_scales_the_budget(self):
        # Ten states' worth of ultra entries -> depth 10 for one receiver.
        limit = 10 * 3 * 10 ** 6 * 7
        self.assertEqual(server.clamp_lookahead_depth(256, 1, *ULTRA, index_limit=limit),
                         (10, True))

    def test_boundary_depth_is_not_clamped(self):
        self.assertEqual(server.clamp_lookahead_depth(204, 1, *ULTRA), (204, False))

    def test_single_infeasible_state_raises_typed_error(self):
        # 205 receivers at ultra: even depth 1 needs 205 * 21e6 > 2^32.
        with self.assertRaises(server.LahIndexLimitError):
            server.clamp_lookahead_depth(1, 205, *ULTRA)

    def test_invalid_inputs_rejected(self):
        with self.assertRaises(ValueError):
            server.clamp_lookahead_depth(0, 1, *ULTRA)
        with self.assertRaises(ValueError):
            server.clamp_lookahead_depth(256, 0, *ULTRA)


class ClampGuardTest(unittest.TestCase):
    """SionnaEnv._clamp_lookahead_depth: GPU guard, warning, sub_mode."""

    def env(self, uses_gpu=True):
        # Bare instance: the guard only reads the preset / backend attributes.
        env = server.SionnaEnv.__new__(server.SionnaEnv)
        env.uses_gpu = uses_gpu
        env.rt_mode = 3
        env._apply_rt_preset(3)  # ultra bundle
        env._lah_depth_clamp_warned = False
        env.sub_mode = 256
        return env

    def test_gpu_ultra_clamps_and_warns_exactly_once(self):
        env = self.env()
        stdout = io.StringIO()
        with redirect_stdout(stdout):
            first = env._clamp_lookahead_depth(256, 1)
            second = env._clamp_lookahead_depth(256, 1)
        self.assertEqual((first, second), (204, 204))
        text = stdout.getvalue()
        self.assertEqual(text.count("WARNING"), 1)
        self.assertIn("reduced from 256 to 204", text)
        # sub_mode is NOT mutated: only the effective depth per request shrinks.
        self.assertEqual(env.sub_mode, 256)

    def test_switching_back_to_normal_restores_full_depth(self):
        env = self.env()
        with redirect_stdout(io.StringIO()):
            self.assertEqual(env._clamp_lookahead_depth(256, 1), 204)
            env.set_rt_mode(2)
            self.assertEqual(env._clamp_lookahead_depth(256, 1), 256)
        self.assertEqual(env.sub_mode, 256)

    def test_cpu_backend_never_clamps_or_warns(self):
        # No 2^32 index limit on CPU; memory pressure uses the worker
        # recovery path instead.
        env = self.env(uses_gpu=False)
        stdout = io.StringIO()
        with redirect_stdout(stdout):
            self.assertEqual(env._clamp_lookahead_depth(256, 1), 256)
        self.assertEqual(stdout.getvalue(), "")

    def test_infeasible_receiver_count_raises_typed_error(self):
        env = self.env()
        with redirect_stdout(io.StringIO()), self.assertRaises(server.LahIndexLimitError):
            env._clamp_lookahead_depth(1, 205)


class ClampEndToEndTest(unittest.TestCase):
    """Wiring: an ultra + sub_mode=256 request on a GPU-flagged env must
    produce 204 (not 256) look-ahead snapshots through the full mode-3 LAH
    path. The PathSolver/Transmitter/Receiver are mocked with the frozen
    fixture from test_lookahead_storage, so this runs on CPU."""

    def env(self):
        env = server.SionnaEnv(rt_mode=3, VERBOSE=False, mobility_history_limit=1,
                               equidistant_walk_steps=1_000_000)
        env.uses_gpu = True  # exercise the guard on CPU (PathSolver is mocked)
        env.scene = _Scene()
        env.node_info = {0: ConstantMobility(0, [3, 2, 2], history_limit=1),
            1: RandomWalkMobility(1, [4, 3, 1], RandomWalkMobility.MODE_TIME, 5_000_000,
                RandomWalkMobility.SPEED_CONSTANT, (1,), RandomWalkMobility.DIRECTION_UNIFORM,
                (-np.pi, np.pi), rng=np.random.default_rng(73), history_limit=1)}
        env.node_orientations = {0: [0, 0, 0], 1: [0, 0, 0]}
        env.rx_array_config, env.tx_array_config = RX_ARRAY_DEFAULTS, TX_ARRAY_DEFAULTS
        env.sim_time, env.sub_mode, env.fc = 0, 256, 5.18e9
        env.fft_size = 8
        env.time_evo_model = 'position'
        env.fixed_coherence_time_ns = 5_000_000
        env.frequencies, env.my_seed = np.arange(8, dtype=int), 42
        return env

    def compute(self, env, stdout):
        request = message_pb2.ChannelStateRequest(tx_node=0, rx_node=1, time=1_000_000)
        response = message_pb2.Wrapper()
        with ExitStack() as stack:
            stack.enter_context(redirect_stdout(stdout))
            stack.enter_context(patch.object(server, 'Transmitter', _Radio))
            stack.enter_context(patch.object(server, 'Receiver', _Radio))
            factory = lambda **options: lambda scene, **kwargs: _Paths(scene)
            stack.enter_context(patch.object(server, 'PathSolver', side_effect=factory))
            env.compute_cfr_with_lookahead(request, response)
        return response

    def test_ultra_request_yields_clamped_204_snapshots_with_one_warning(self):
        env = self.env()
        stdout = io.StringIO()
        response = self.compute(env, stdout)
        # One csi entry per look-ahead state: clamped 204, not 256.
        self.assertEqual(len(response.channel_state_response.csi), 204)
        self.assertEqual(env.sub_mode, 256)  # never mutated
        text = stdout.getvalue()
        self.assertEqual(text.count("WARNING"), 1)
        self.assertIn("reduced from 256 to 204", text)
        # A second request in the same session must not repeat the warning.
        self.compute(env, stdout)
        self.assertEqual(stdout.getvalue().count("WARNING"), 1)

    def test_normal_request_yields_full_256_snapshots(self):
        env = self.env()
        env.set_rt_mode(2)  # normal preset: budget 858 states >= 256
        stdout = io.StringIO()
        response = self.compute(env, stdout)
        self.assertEqual(len(response.channel_state_response.csi), 256)
        self.assertNotIn("WARNING", stdout.getvalue())


if __name__ == '__main__':
    unittest.main()