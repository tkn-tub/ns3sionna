"""CPU references for the IRS experiment, profile control and native channel exchange."""

import os
from pathlib import Path
import re
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
import unittest

import numpy as np

from common import message_pb2
from rt_worker_session import IsolatedSession, SessionFactory


MODULE = Path(__file__).resolve().parents[3]
SERVER = MODULE / "model" / "ns3sionna"
NS3 = MODULE.parents[1]
TX = np.array([1.0, 1.5, 1.0])
RX = np.array([2.0, 2.5, 1.0])
CARRIER_HZ = 5.21e9
LIGHT_SPEED_M_S = 299792458.0
CELL_PITCH_M = 0.025
SERVER_READY = "Sionna server socket ready at "


def cpu_environment():
    return {**os.environ, "CUDA_VISIBLE_DEVICES": "",
            "PYTHONPATH": os.pathsep.join((str(SERVER), str(SERVER / "tests")))}


def reference_cells(rows, columns, rx=RX, tx=TX):
    """Independent scalar aperture reference for the fixture's +X-facing panel."""
    centers = np.array([(0.1, 2.0 + CELL_PITCH_M * (column - (columns - 1) / 2),
                         1.0 + CELL_PITCH_M * (row - (rows - 1) / 2))
                        for row in range(rows) for column in range(columns)])
    from_tx = np.linalg.norm(tx - centers, axis=1)
    from_rx = np.linalg.norm(rx - centers, axis=1)
    projected_efficiency = 0.8 * (tx[0] - 0.1) * (rx[0] - 0.1)
    amplitude = CELL_PITCH_M**2 * np.sqrt(projected_efficiency) / (4 * np.pi * (from_tx * from_rx)**1.5)
    return amplitude, (from_tx + from_rx) / LIGHT_SPEED_M_S


def irs_only_env():
    from ns3sionna_server import SionnaEnv

    env = SionnaEnv(model_folder=SERVER / "models", rt_fast=True, VERBOSE=False)
    # Keep real Mitsuba visibility and remove the independent environment paths.
    env.rt_los = env.rt_specular_reflection = env.rt_refraction = False
    env.rt_samples_per_src = 16
    return env


def serve_irs_only():
    irs_only_env().run("tcp://127.0.0.1:*")


class CpuIrsWorkerFactory(SessionFactory):
    def __call__(self):
        return self._dispatch_for_env(irs_only_env())


def irs_initialization():
    init = message_pb2.SimInitMessage(scene_fname="simple_room/simple_room.xml", seed=1,
                                      frequency=5210, channel_bw=20, fft_size=256,
                                      subcarrier_spacing=78125, mode=3, sub_mode=3,
                                      time_evo_model="position", fixed_coherence_time_ms=10)
    for array in (init.tx_array, init.rx_array):
        array.num_rows = array.num_cols = 1
        array.vertical_spacing = array.horizontal_spacing = 0.5
        array.pattern, array.polarization = "iso", "V"
    for node_id, position in enumerate((TX, RX)):
        node = init.nodes.add(id=node_id)
        pos = node.constant_position_model.position
        pos.x, pos.y, pos.z = position
        node.orientation.SetInParent()
    init.passive_irs.CopyFrom(message_pb2.PassiveIrsConfig(
        x_m=0.1, y_m=2, z_m=1, rows=1, columns=2, row_pitch_m=CELL_PITCH_M,
        column_pitch_m=CELL_PITCH_M, phase_rad=[0.0, 0.7], reflection_efficiency=0.8))
    return init


def wait_for_endpoint(process, log):
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline and process.poll() is None:
        for line in log.read_text().splitlines():
            if line.startswith(SERVER_READY):
                return line.removeprefix(SERVER_READY)
        time.sleep(0.05)
    raise RuntimeError(f"IRS test server did not start:\n{log.read_text()}")


class IrsStage1Test(unittest.TestCase):
    def test_16x16_profiles_match_aperture_reference_over_every_tone(self):
        with TemporaryDirectory() as directory:
            output = Path(directory) / "cfr.csv"
            run = subprocess.run(
                [sys.executable, str(MODULE / "examples/compare-passive-irs-16x16.py"),
                 "--optimize-offset", "--output", str(output)],
                env=cpu_environment(), capture_output=True, text=True, timeout=90)
            self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
            cfr = np.genfromtxt(output, delimiter=",", names=True)

        offsets = np.arange(-128, 128) * 78125
        np.testing.assert_array_equal(cfr["offset_hz"], offsets)
        amplitude, delays = reference_cells(rows=16, columns=16)
        direct_delay = np.linalg.norm(RX - TX) / LIGHT_SPEED_M_S
        propagation = np.exp(-2j * np.pi * (CARRIER_HZ + offsets[:, None]) * (delays - direct_delay))
        uniform = propagation @ amplitude
        focused = propagation @ (amplitude * np.exp(2j * np.pi * CARRIER_HZ * delays))
        baseline = cfr["without_irs_real"] + 1j * cfr["without_irs_imag"]
        overlap = np.vdot(baseline, focused)
        optimized = focused * np.conj(overlap) / abs(overlap)
        for label, expected in (("uniform", uniform), ("focused", focused),
                                ("focused_optimized", optimized)):
            with self.subTest(profile=label):
                combined = cfr[f"{label}_real"] + 1j * cfr[f"{label}_imag"]
                # The RT direct-path time reference is returned in single precision.
                np.testing.assert_allclose(combined - baseline, expected, rtol=2e-6, atol=5e-8)

        expected_power = np.mean(np.abs(baseline)**2 + np.abs(focused)**2) + 2 * abs(overlap) / len(offsets)
        measured_power = np.mean(cfr["focused_optimized_real"]**2 + cfr["focused_optimized_imag"]**2)
        np.testing.assert_allclose(measured_power, expected_power, rtol=2e-5, atol=0)
        self.assertGreater(measured_power, np.mean(np.abs(baseline)**2))

    def test_native_client_receives_irs_delay_loss_and_complex_cfr(self):
        phase = 0.7
        channels, stdout, _ = self.run_native_client(phase)
        self.assert_irs_channel(channels["after"], stdout, [0.0, phase])

    def test_native_lookahead_discards_future_csi_after_profile_switch(self):
        phase = 0.7
        channels, stdout, server_log = self.run_native_client(phase, "--switchProfile=1")
        self.assertIn("switch_time_ns=10000000 snapshots_before=2 refreshed_snapshots=3", stdout)
        self.assertEqual(server_log.count("with LAH=3"), 2, server_log)
        self.assert_irs_channel(channels["after"], stdout, [0.0, phase + np.pi])

    def test_native_moving_receiver_recomputes_lookahead_on_the_same_trajectory(self):
        self.assert_moving_lookahead(moving_focus=False)

    def test_native_mimo_moving_receiver_exports_port_cfr_and_cached_revision(self):
        phase = 0.7
        channels, stdout, server_log = self.run_native_client(
            phase, "--mimo=1", "--switchProfile=1", "--movingRx=1", samples=("before", "20ms", "30ms"))
        self.assertIn("switch_time_ns=10000000 snapshots_before=2 refreshed_snapshots=3", stdout)
        self.assertEqual(server_log.count("with LAH=3"), 2, server_log)

        offsets = np.arange(-384, 384) * 78125
        port_spacing = 0.5 * LIGHT_SPEED_M_S / CARRIER_HZ
        tx_ports = TX + np.array([[0, -port_spacing / 2, 0], [0, port_spacing / 2, 0]])
        for label, time_ns, revision in (("before", 10_000_000, 0), ("after", 10_000_000, 1),
                                         ("20ms", 20_000_000, 1), ("30ms", 30_000_000, 1)):
            with self.subTest(sample=label):
                export = channels[label]
                np.testing.assert_array_equal(export["offset_hz"], np.repeat(offsets, 4))
                np.testing.assert_array_equal(export["rx_port"], np.tile([0, 0, 1, 1], offsets.size))
                np.testing.assert_array_equal(export["tx_port"], np.tile([0, 1, 0, 1], offsets.size))
                np.testing.assert_array_equal(export["csi_time_ns"], time_ns)
                np.testing.assert_array_equal(export["irs_revision"], revision)

                # The RX array is rotated 90 degrees about +Z. Its first
                # local port at negative Y is therefore on the +X side.
                rx_center = RX + np.array([10.0, 0, 0]) * time_ns / 1e9
                rx_ports = rx_center + np.array([[port_spacing / 2, 0, 0], [-port_spacing / 2, 0, 0]])
                pair_paths = [reference_cells(1, 2, rx=rx, tx=tx)
                              for rx in rx_ports for tx in tx_ports]
                first = min(delays.min() for _, delays in pair_paths)
                np.testing.assert_array_equal(export["delay_ns"], round(first * 1e9))
                reflection = np.exp(1j * np.array([0, phase + revision * np.pi]))
                raw = np.column_stack([
                    np.exp(-2j * np.pi * (CARRIER_HZ + offsets[:, None]) * (delays - first))
                    @ (amplitude * reflection) for amplitude, delays in pair_paths
                ])
                power = np.mean(np.abs(raw)**2)
                np.testing.assert_allclose(export["wb_loss_db"], -10 * np.log10(power), rtol=0, atol=2e-6)
                exported = (export["real"] + 1j * export["imag"]).reshape(-1, 4)
                np.testing.assert_allclose(exported, raw / np.sqrt(power), rtol=2e-6, atol=2e-7)

    def test_native_irs_wall_before_matches_analytic_channel(self):
        channels, _, _ = self.run_native_client(0.7, "--irsWallPaths=before")
        self.assert_wall_channel(channels["after"], ("before",))

    def test_native_irs_wall_after_matches_analytic_channel(self):
        channels, _, _ = self.run_native_client(0.7, "--irsWallPaths=after")
        self.assert_wall_channel(channels["after"], ("after",))

    def test_native_irs_wall_families_follow_moving_mimo_receiver_through_lookahead(self):
        self.assert_moving_wall_channel("full", ("direct", "before", "after"))

    def test_native_irs_double_wall_matches_analytic_channel(self):
        channels, _, _ = self.run_native_client(0.7, "--irsWallPaths=double")
        self.assert_wall_channel(channels["after"], ("double",), two_walls=True)

    def test_native_irs_double_wall_with_moving_mimo_receiver_and_lookahead(self):
        self.assert_moving_wall_channel("all", ("direct", "before", "after", "double"),
                                        two_walls=True)

    def assert_moving_wall_channel(self, mode, families, two_walls=False):
        channels, stdout, server_log = self.run_native_client(
            0.7, f"--irsWallPaths={mode}", "--switchProfile=1", "--movingRx=1", "--mimo=1",
            samples=("before", "20ms", "30ms"))
        self.assertIn("switch_time_ns=10000000 snapshots_before=2 refreshed_snapshots=3", stdout)
        self.assertEqual(server_log.count("with LAH=3"), 2, server_log)
        for label, time_ns, revision in (("before", 10_000_000, 0), ("after", 10_000_000, 1),
                                         ("20ms", 20_000_000, 1), ("30ms", 30_000_000, 1)):
            with self.subTest(sample=label):
                self.assert_wall_channel(channels[label], families, time_ns, revision, ports=2,
                                         two_walls=two_walls)

    def assert_wall_channel(self, export, families, time_ns=0, revision=0, ports=1, two_walls=False):
        # Independent unfolded-plane reference. For either constant-y wall the x
        # component of the IRS arrival/departure vector is unchanged by unfolding.
        tx = np.array([2.0, -1.0, 1.5])
        rx = np.array([3.0 + 10 * time_ns / 1e9, 0.5, 1.5])
        spacing = LIGHT_SPEED_M_S / (2 * CARRIER_HZ)
        port_offsets = (np.arange(ports) - (ports - 1) / 2) * spacing
        tx_ports = tx + np.outer(port_offsets, [0, 1, 0])
        rx_ports = rx + np.outer(port_offsets, [-1, 0, 0])
        cells = np.array([[0, -CELL_PITCH_M / 2, 1.5], [0, CELL_PITCH_M / 2, 1.5]])
        walls = [(2, complex(0.45, -0.3))]
        if two_walls:
            walls.append((-2, complex(0.32, 0.17)))
        gamma_cell = np.sqrt(0.8) * np.exp(1j * np.array([0, 0.7 + revision * np.pi]))

        def unfolded_legs(port):
            direct = (port, 1)
            reflected = [(np.array([port[0], 2 * y - port[1], port[2]]), gamma)
                         for y, gamma in walls]
            return direct, reflected

        def pair_paths(tx_port, rx_port):
            tx_direct, tx_images = unfolded_legs(tx_port)
            rx_direct, rx_images = unfolded_legs(rx_port)
            families_to_legs = {
                "direct": ([tx_direct], [rx_direct]),
                "before": (tx_images, [rx_direct]),
                "after": ([tx_direct], rx_images),
                "double": (tx_images, rx_images),
            }
            for family in families:
                incoming, outgoing = families_to_legs[family]
                for lit, tx_gamma in incoming:
                    for observed, rx_gamma in outgoing:
                        d_tx = np.linalg.norm(lit - cells, axis=1)
                        d_rx = np.linalg.norm(observed - cells, axis=1)
                        amplitude = (CELL_PITCH_M**2 / (4 * np.pi)
                                     * np.sqrt(lit[0] * observed[0]) / (d_tx * d_rx)**1.5)
                        yield ((d_tx + d_rx) / LIGHT_SPEED_M_S,
                               amplitude * gamma_cell * tx_gamma * rx_gamma)

        pairs = [list(pair_paths(t, r)) for r in rx_ports for t in tx_ports]
        first = min(delays.min() for pair in pairs for delays, _ in pair)
        offsets = np.arange(-384, 384) * 78125
        raw = np.column_stack([
            sum(np.exp(-2j * np.pi * (CARRIER_HZ + offsets[:, None]) * (delays - first))
                @ amplitude for delays, amplitude in pair)
            for pair in pairs
        ])
        power = np.mean(np.abs(raw)**2)
        np.testing.assert_array_equal(export["offset_hz"], np.repeat(offsets, ports**2))
        np.testing.assert_array_equal(export["rx_port"], np.tile(np.repeat(np.arange(ports), ports), offsets.size))
        np.testing.assert_array_equal(export["tx_port"], np.tile(np.arange(ports), offsets.size * ports))
        np.testing.assert_array_equal(export["csi_time_ns"], time_ns)
        np.testing.assert_array_equal(export["irs_revision"], revision)
        first_ns = first * 1e9
        loss_db = -10 * np.log10(power)
        expected_cfr = raw / np.sqrt(power)
        np.testing.assert_array_equal(export["delay_ns"], round(first_ns))
        np.testing.assert_allclose(export["wb_loss_db"], loss_db, rtol=0, atol=3e-6)
        cfr = (export["real"] + 1j * export["imag"]).reshape(-1, ports**2)
        np.testing.assert_allclose(cfr, expected_cfr, rtol=3e-6, atol=3e-7)
        print(f"IRS wall paths={','.join(families)} time_ns={time_ns} revision={revision} "
              f"delay_ns={int(export['delay_ns'][0])} reference_delay_ns={first_ns:.6f} "
              f"loss_db={export['wb_loss_db'][0]:.10f} reference_loss_db={loss_db:.10f} "
              f"max_normalized_cfr_error={np.max(np.abs(cfr - expected_cfr)):.3g}", flush=True)

    def test_native_in_band_update_applies_at_reception_plus_delay(self):
        delay_ns = 12_000_000
        channels, stdout, server_log = self.run_native_client(
            0.7, "--switchProfile=1", "--movingRx=1", "--inBandDelayMs=12",
            samples=("initial", "sent", "received", "deadline_minus_tick", "future"))
        received = re.search(r"^control_rx_ns=(\d+)$", stdout, re.M)
        self.assertIsNotNone(received, stdout + server_log)
        received_ns = int(received[1])
        self.assertGreater(received_ns, 10_000_000)
        self.assertLess(received_ns, 18_000_000)
        activation_ns = received_ns + delay_ns

        samples = (
            ("initial", 0, 0, 0),
            ("sent", 10_000_000, 10_000_000, 0),
            ("received", received_ns, 10_000_000, 0),
            ("deadline_minus_tick", activation_ns - 1, 20_000_000, 0),
            ("after", activation_ns, activation_ns, 1),
            ("future", activation_ns + 10_000_000, activation_ns + 10_000_000, 1),
        )
        for label, now_ns, csi_ns, revision in samples:
            with self.subTest(sample=label):
                export = channels[label]
                self.assert_in_band_sample(export, stdout, label, now_ns, csi_ns, revision)
                print(f"IRS in-band {label}: time_ns={now_ns} "
                      f"csi_time_ns={int(export['csi_time_ns'][0])} "
                      f"revision={int(export['irs_revision'][0])}", flush=True)

    def test_native_missing_in_band_frame_keeps_old_profile(self):
        channels, stdout, server_log = self.run_native_client(
            0.7, "--switchProfile=1", "--movingRx=1", "--inBandDelayMs=5",
            "--dropControl=1", samples=("initial", "sent"))
        self.assertNotIn("control_rx_ns=", stdout, server_log)
        export = channels["after"]
        self.assert_in_band_sample(export, stdout, "after", 17_000_000, 10_000_000, 0)
        print(f"IRS undelivered: time_ns=17000000 csi_time_ns={int(export['csi_time_ns'][0])} "
              f"revision={int(export['irs_revision'][0])}", flush=True)

    def assert_in_band_sample(self, cfr, stdout, label, now_ns, csi_ns, revision):
        np.testing.assert_array_equal(cfr["csi_time_ns"], csi_ns)
        np.testing.assert_array_equal(cfr["irs_revision"], revision)
        pose = RX + np.array([10.0, 0.0, 0.0]) * csi_ns / 1e9
        metadata = re.search(
            rf"^(irs=1 [^\n]+)\nsample={label} time_ns={now_ns} rx_x_m=(\S+) rx_y_m=(\S+) rx_z_m=(\S+)$",
            stdout, re.M)
        self.assertIsNotNone(metadata, stdout)
        np.testing.assert_allclose([float(value) for value in metadata.groups()[1:]], pose,
                                   rtol=0, atol=1e-12)
        self.assert_irs_channel(cfr, metadata[1], [0.0, 0.7 + revision * np.pi],
                                rx=pose, carrier_hz=5.20e9)

    def test_native_focus_on_moving_receiver_uses_switch_time_and_refreshes_lookahead(self):
        self.assert_moving_lookahead(moving_focus=True)

    def test_native_focus_on_point_applies_common_phase_offset(self):
        offset = -0.4
        channels, stdout, _ = self.run_native_client(
            0.7, "--switchProfile=1", "--focusTarget=point", f"--focusOffset={offset}")
        _, focus_delays = reference_cells(rows=1, columns=2, rx=np.array([2.4, 2.25, 1.0]))
        self.assert_irs_channel(channels["after"], stdout, 2 * np.pi * CARRIER_HZ * focus_delays + offset)

    def assert_moving_lookahead(self, moving_focus):
        phase = 0.7
        offset = 0.37
        options = ["--switchProfile=1", "--movingRx=1"]
        if moving_focus:
            options.extend(("--focusTarget=node", f"--focusOffset={offset}"))
        channels, stdout, server_log = self.run_native_client(
            phase, *options, samples=("before", "20ms", "30ms"))
        self.assertIn("switch_time_ns=10000000 snapshots_before=2 refreshed_snapshots=3", stdout)
        self.assertEqual(server_log.count("with LAH=3"), 2, server_log)

        _, focus_delays = reference_cells(rows=1, columns=2, rx=RX + np.array([0.1, 0, 0]))
        new_profile = (2 * np.pi * CARRIER_HZ * focus_delays + offset
                       if moving_focus else [0.0, phase + np.pi])
        samples = re.findall(r"^(irs=1 [^\n]+)\nsample=(\S+) time_ns=(\d+)"
                             r" rx_x_m=(\S+) rx_y_m=(\S+) rx_z_m=(\S+)$", stdout, re.M)
        self.assertEqual([sample[1] for sample in samples], ["before", "after", "20ms", "30ms"], stdout)
        for sample, expected_time in zip(samples, (10_000_000, 10_000_000, 20_000_000, 30_000_000)):
            metadata, label, time_ns, x, y, z = sample
            with self.subTest(sample=label):
                self.assertEqual(int(time_ns), expected_time)
                expected_rx = RX + np.array([10.0, 0.0, 0.0]) * expected_time / 1e9
                np.testing.assert_allclose([float(x), float(y), float(z)], expected_rx, rtol=0, atol=1e-12)
                expected_phases = [0.0, phase] if label == "before" else new_profile
                self.assert_irs_channel(channels[label], metadata, expected_phases, rx=expected_rx)

    def test_router_update_is_atomic_and_idempotent(self):
        from ns3sionna_router import SessionRouter

        router = SessionRouter(irs_only_env, max_sessions=1, idle_timeout=60)
        peer = b"test"
        self.addCleanup(lambda: router.close(peer, "cleanup") if peer in router.sessions else None)
        init = message_pb2.Wrapper(sim_init_msg=irs_initialization())
        self.assertTrue(router.dispatch(peer, init.SerializeToString()).sim_ack.no_error)
        env = router.sessions[peer].env

        def update(revision, time_ns, phases):
            wrapper = message_pb2.Wrapper(irs_profile_update=message_pb2.IrsProfileUpdate(
                revision=revision, time_ns=time_ns, phase_rad=phases))
            return router.dispatch(peer, wrapper.SerializeToString()).irs_profile_update_ack

        original = env.passive_irs.reflection.copy()
        rejected = update(1, 10_000_000, [0.0, float("nan")])
        self.assertEqual(rejected.revision, 0)
        self.assertIn("finite", rejected.error_msg)
        np.testing.assert_array_equal(env.passive_irs.reflection, original)
        applied = update(1, 10_000_000, [0.0, 1.4])
        self.assertEqual(applied.revision, 1)
        self.assertEqual(applied.error_msg, "")
        self.assertEqual(update(1, 10_000_000, [0.0, 1.4]), applied)
        self.assertIn("next revision", update(1, 10_000_000, [0.0, 0.7]).error_msg)
        self.assertIn("predates", update(2, 9_000_000, [0.0, 0.7]).error_msg)
        np.testing.assert_allclose(env.passive_irs.reflection, np.sqrt(0.8) * np.exp(1j * np.array([0, 1.4])))

        poses_before_rejection = env.node_info
        time_before_rejection = env.sim_time
        profile_before_rejection = env.passive_irs.phases.copy()
        behind_panel = message_pb2.IrsFocus(tx_node=0, point=message_pb2.IrsFocus.Point(x_m=-1))
        wrapper = message_pb2.Wrapper(irs_profile_update=message_pb2.IrsProfileUpdate(
            revision=2, time_ns=20_000_000, focus=behind_panel))
        rejected_focus = router.dispatch(peer, wrapper.SerializeToString()).irs_profile_update_ack
        self.assertIn("in front of the panel", rejected_focus.error_msg)
        self.assertEqual(rejected_focus.revision, 1)
        self.assertEqual(env.sim_time, time_before_rejection)
        self.assertIs(env.node_info, poses_before_rejection)
        np.testing.assert_array_equal(env.passive_irs.phases, profile_before_rejection)

    def test_worker_recovers_profile_acknowledged_after_last_channel_request(self):
        factory = CpuIrsWorkerFactory(str(SERVER / "models"), rt_fast=True, mobility_checkpoint=True)
        session = IsolatedSession(factory, timeout=30, max_journal_bytes=1_000_000)
        self.addCleanup(session.release)
        ok, detail = session.init_simulation_env(irs_initialization())
        self.assertTrue(ok, detail)
        before = message_pb2.Wrapper()
        session.compute_cfr(message_pb2.ChannelStateRequest(tx_node=0, rx_node=1, time=0), before)
        reply = message_pb2.Wrapper()
        session.update_irs_profile(message_pb2.IrsProfileUpdate(
            revision=1, time_ns=10_000_000, phase_rad=[0, 0.7 + np.pi]), reply)
        self.assertEqual(reply.irs_profile_update_ack.revision, 1)
        self.assertEqual(reply.irs_profile_update_ack.error_msg, "")
        # Fail before any CFR request can checkpoint the new profile again.
        session.worker._process.kill()
        session.worker._process.join(5)
        after = message_pb2.Wrapper()
        session.compute_cfr(message_pb2.ChannelStateRequest(tx_node=0, rx_node=1, time=10_000_000), after)
        self.assertEqual(session.worker.restarts, 1)
        previous = before.channel_state_response.csi[1].rx_nodes[0]
        current = after.channel_state_response.csi[0].rx_nodes[0]
        self.assertNotAlmostEqual(previous.wb_loss, current.wb_loss)
        self.assertEqual(previous.delay, current.delay)

    def test_worker_restores_resolved_focus_even_after_receiver_has_moved(self):
        init = irs_initialization()
        walk = init.nodes[1].random_walk_model
        walk.position.x, walk.position.y, walk.position.z = RX
        walk.speed.constant.value = 10.0
        walk.direction.constant.value = 0.0
        walk.time_value = 1_000_000_000
        factory = CpuIrsWorkerFactory(str(SERVER / "models"), rt_fast=True, mobility_checkpoint=True)
        session = IsolatedSession(factory, timeout=30, max_journal_bytes=1_000_000)
        self.addCleanup(session.release)
        ok, detail = session.init_simulation_env(init)
        self.assertTrue(ok, detail)
        ack = message_pb2.Wrapper()
        session.update_irs_profile(message_pb2.IrsProfileUpdate(
            revision=1, time_ns=10_000_000,
            focus=message_pb2.IrsFocus(tx_node=0, rx_node=1, phase_offset_rad=0.37)), ack)
        self.assertEqual(ack.irs_profile_update_ack.revision, 1)
        self.assertEqual(ack.irs_profile_update_ack.error_msg, "")

        request = message_pb2.ChannelStateRequest(tx_node=0, rx_node=1, time=20_000_000)
        before = message_pb2.Wrapper()
        session.compute_cfr(request, before)
        session.worker._process.kill()
        session.worker._process.join(5)
        after = message_pb2.Wrapper()
        session.compute_cfr(request, after)
        self.assertEqual(session.worker.restarts, 1)
        self.assertEqual(before, after)

    def run_native_client(self, phase, *options, samples=()):
        binaries = sorted((NS3 / "build/contrib/sionna/examples").glob("ns3*-ns3sionna-example-passive-irs-*"))
        self.assertEqual(len(binaries), 1, "Build exactly one ns3sionna-example-passive-irs target")
        with TemporaryDirectory() as directory:
            output = Path(directory) / "cfr.csv"
            log = Path(directory) / "server.log"
            with log.open("w") as stream, subprocess.Popen(
                    [sys.executable, "-u", "-c", "from test_irs_stage1 import serve_irs_only; serve_irs_only()"],
                    env=cpu_environment(), stdout=stream, stderr=subprocess.STDOUT) as peer:
                try:
                    endpoint = wait_for_endpoint(peer, log)
                    run = subprocess.run(
                        [str(binaries[0]), f"--serverUrl={endpoint}", f"--secondPhase={phase}",
                         f"--cfrCsv={output}", *options], cwd=NS3, capture_output=True, text=True, timeout=30)
                    self.assertEqual(run.returncode, 0, run.stdout + run.stderr + log.read_text())
                    self.assertEqual(peer.wait(timeout=10), 0, log.read_text())
                finally:
                    if peer.poll() is None:
                        peer.kill()
            channels = {"after": np.genfromtxt(output, delimiter=",", names=True)}
            for sample in samples:
                channels[sample] = np.genfromtxt(f"{output}.{sample}", delimiter=",", names=True)
            return channels, run.stdout, log.read_text()

    def assert_irs_channel(self, cfr, stdout, phases, rx=RX, carrier_hz=CARRIER_HZ):
        metadata = re.search(r"^irs=1 delay_ns=(\d+) wb_loss_db=([0-9.eE+-]+)", stdout, re.M)
        self.assertIsNotNone(metadata, stdout)
        amplitude, delays = reference_cells(rows=1, columns=2, rx=rx)
        first = delays.min()
        self.assertEqual(int(metadata[1]), round(first * 1e9))
        # The native helper includes its threefold guard grid.
        offsets = np.arange(-384, 384) * 78125
        np.testing.assert_array_equal(cfr["offset_hz"], offsets)
        propagation = np.exp(-2j * np.pi * (carrier_hz + offsets[:, None]) * (delays - first))
        raw = propagation @ (amplitude * np.exp(1j * np.asarray(phases)))
        power = np.mean(np.abs(raw)**2)
        self.assertAlmostEqual(float(metadata[2]), -10 * np.log10(power), places=8)
        np.testing.assert_allclose(cfr["real"] + 1j * cfr["imag"], raw / np.sqrt(power),
                                   rtol=2e-9, atol=2e-10)
