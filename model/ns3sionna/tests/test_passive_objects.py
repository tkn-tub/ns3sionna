'''
CPU-only tests for the passive-object (device-free localization) support:

- WaypointMobility: analytic waypoint motion (straight path, pauses,
  endpoints, validation, monotonicity, determinism) and the cumulative
  distance traveled that drives the walk-animation gait phase
- server-side passive-object configuration validation (ID range, collisions,
  LAH rejection, coherence-time requirement, material resolution,
  orientation conversion, mesh/animation XOR)
- walk-animation manifest loading (frame validation, forward-axis baking,
  constant-center normalization) and gait interpolation math
- proto round-trip for PassiveObject (with animation), NodeInfo.WaypointModel

author: Zubow
'''

import io
import json
import os
import struct
import tempfile
import unittest
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from common import message_pb2
from mobility import WaypointMobility, ConstantMobility
import ns3sionna_server as server
from rt_worker_session import IsolatedSession, SessionFactory
from ns3sionna_router import SessionRouter


def _waypoint_msg(x, y, z, pause=0.0):
    waypoint = message_pb2.SimInitMessage.NodeInfo.WaypointModel.Waypoint()
    waypoint.position.x = x
    waypoint.position.y = y
    waypoint.position.z = z
    waypoint.pause_s = pause
    return waypoint


def _passive_msg(object_id=1_000_001, mesh_file="models/human.obj", material="",
                 speed=1.2, waypoints=((0.0, 0.0, 0.9), (3.0, 0.0, 0.9)),
                 align_to_heading=True, orientation=None):
    message = message_pb2.SimInitMessage.PassiveObject()
    message.id = object_id
    message.mesh_file = mesh_file
    message.material = material
    message.align_to_heading = align_to_heading
    for position in waypoints:
        message.mobility.waypoints.append(_waypoint_msg(*position))
    message.mobility.speed = speed
    if orientation is not None:
        message.orientation.azimuth = orientation[0]
        message.orientation.elevation = orientation[1]
        message.orientation.roll = orientation[2]
    return message


def _init_msg(passive_messages=(), node_ids=(), mode=-1, coherence_ms=10):
    message = message_pb2.SimInitMessage()
    message.mode = mode
    message.fixed_coherence_time_ms = coherence_ms
    for node_id in node_ids:
        node = message.nodes.add()
        node.id = node_id
        node.constant_position_model.position.x = 1.0
    for passive_message in passive_messages:
        message.passive_objects.append(passive_message)
    return message


def _write_ply(path, vertices, faces):
    '''Minimal binary_little_endian PLY writer (float x/y/z + triangle faces).'''
    header = ("ply\n"
              "format binary_little_endian 1.0\n"
              f"element vertex {len(vertices)}\n"
              "property float x\n"
              "property float y\n"
              "property float z\n"
              f"element face {len(faces)}\n"
              "property list uchar int vertex_indices\n"
              "end_header\n").encode("ascii")
    with open(path, "wb") as handle:
        handle.write(header)
        for vertex in vertices:
            handle.write(struct.pack("<3f", *vertex))
        for face in faces:
            handle.write(bytes([len(face)]))
            handle.write(struct.pack(f"<{len(face)}i", *face))


def _animation_fixture(directory, n_frames=3, offset_x=0.1, stride=1.194,
                       corrupt_frame=None, drop_frames=(),
                       frames_dir="frames/frame_####.ply", omit_keys=()):
    '''
    Synthetic walk animation: each frame is a square in the XZ plane plus a
    "forward" vertex at y = -1 (the exported mesh convention: forward = -Y),
    shifted by k * offset_x along x. Returns the manifest path.

    corrupt_frame: frame index written with one vertex fewer (topology error).
    drop_frames: frame indices whose PLY is not written (missing-file error).
    omit_keys: manifest keys to leave out (missing-key error).
    '''
    frames_directory = os.path.join(directory, os.path.dirname(frames_dir))
    os.makedirs(frames_directory, exist_ok=True)
    square = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 0.0, 1.0), (0.0, 0.0, 1.0)]
    faces = [(0, 1, 2), (0, 2, 3)]
    for index in range(1, n_frames + 1):
        if index in drop_frames:
            continue
        shift = (index - 1) * offset_x
        vertices = [(x + shift, y, z) for (x, y, z) in square]
        vertices.append((shift, -1.0, 0.5))  # forward vertex (index 4)
        if index == corrupt_frame:
            vertices = vertices[:4]
        _write_ply(os.path.join(frames_directory, f"frame_{index:04d}.ply"), vertices, faces)
    manifest = {
        "frames": n_frames,
        "frame_start": 1,
        "frame_end": n_frames,
        "stride_per_loop_m": stride,
        "verts_per_frame": 5,
        "files": {"frames_dir": frames_dir},
    }
    for key in omit_keys:
        manifest.pop(key, None)
    manifest_path = os.path.join(directory, "manifest.json")
    with open(manifest_path, "w") as handle:
        json.dump(manifest, handle)
    return manifest_path


class WaypointMobilityTest(unittest.TestCase):
    def test_straight_path_constant_speed(self):
        mobility = WaypointMobility(
            1_000_001, [((0.0, 0.0, 0.0), 0.0), ((10.0, 0.0, 0.0), 0.0)], speed=1.0)
        # t = 2 s
        np.testing.assert_allclose(mobility.get_pos_at(2e9), [2.0, 0.0, 0.0], atol=1e-12)
        np.testing.assert_allclose(mobility.get_velo_at(2e9), [1.0, 0.0, 0.0], atol=1e-12)
        # exactly at the end
        np.testing.assert_allclose(mobility.get_pos_at(10e9), [10.0, 0.0, 0.0], atol=1e-12)
        np.testing.assert_allclose(mobility.get_velo_at(10e9), [0.0, 0.0, 0.0], atol=1e-12)
        # after the last waypoint: stays put
        np.testing.assert_allclose(mobility.get_pos_at(99e9), [10.0, 0.0, 0.0], atol=1e-12)
        np.testing.assert_allclose(mobility.get_velo_at(99e9), [0.0, 0.0, 0.0], atol=1e-12)
        self.assertEqual(mobility.motion_end_time(), 10 * 10**9)

    def test_diagonal_path_and_pauses(self):
        # (0,0,0) -> (3,4,0) at 1 m/s: 5 s travel; 2 s pause at (3,4,0);
        # then 1 s to (3,5,0).
        mobility = WaypointMobility(
            1_000_002,
            [((0.0, 0.0, 0.0), 0.0), ((3.0, 4.0, 0.0), 2.0), ((3.0, 5.0, 0.0), 0.0)],
            speed=1.0)
        # mid first segment
        np.testing.assert_allclose(mobility.get_pos_at(2.5e9), [1.5, 2.0, 0.0], atol=1e-12)
        # inside the pause: standing still at the waypoint
        np.testing.assert_allclose(mobility.get_pos_at(6.0e9), [3.0, 4.0, 0.0], atol=1e-12)
        np.testing.assert_allclose(mobility.get_velo_at(6.0e9), [0.0, 0.0, 0.0], atol=1e-12)
        # one second after the pause ended
        np.testing.assert_allclose(mobility.get_pos_at(8.0e9), [3.0, 5.0, 0.0], atol=1e-12)
        self.assertEqual(mobility.motion_end_time(), 8 * 10**9)

    def test_deterministic_and_reproducible(self):
        waypoints = [((0.0, 0.0, 0.0), 0.0), ((2.0, 1.0, 0.0), 0.5), ((2.0, 1.0, 2.0), 0.0)]
        first = WaypointMobility(1_000_003, waypoints, speed=0.8)
        second = WaypointMobility(1_000_003, waypoints, speed=0.8)
        for t_ns in range(0, 20_000_000_000, 137_000_000):
            np.testing.assert_array_equal(first.get_pos_at(t_ns), second.get_pos_at(t_ns))
            np.testing.assert_array_equal(first.get_velo_at(t_ns), second.get_velo_at(t_ns))

    def test_update_to_time_monotonic_and_history(self):
        mobility = WaypointMobility(
            1_000_004, [((0.0, 0.0, 0.0), 0.0), ((4.0, 0.0, 0.0), 0.0)], speed=1.0)
        mobility.update_to_time(1_000_000_000)
        np.testing.assert_allclose(mobility.pos, [1.0, 0.0, 0.0], atol=1e-12)
        # same time again is a no-op
        mobility.update_to_time(1_000_000_000)
        np.testing.assert_allclose(mobility.pos, [1.0, 0.0, 0.0], atol=1e-12)
        # backwards in time is rejected
        with self.assertRaises(ValueError):
            mobility.update_to_time(500_000_000)
        # history recorded the update
        self.assertIn(1_000_000_000, mobility.pos_history)

    def test_validation(self):
        with self.assertRaises(ValueError):
            WaypointMobility(1, [], speed=1.0)
        with self.assertRaises(ValueError):
            WaypointMobility(1, [((0.0, 0.0, 0.0), 0.0)], speed=0.0)
        with self.assertRaises(ValueError):
            WaypointMobility(1, [((0.0, 0.0, 0.0), 0.0)], speed=-1.0)
        with self.assertRaises(ValueError):
            WaypointMobility(1, [((0.0, 0.0, 0.0), -1.0), ((1.0, 0.0, 0.0), 0.0)], speed=1.0)
        with self.assertRaises(ValueError):
            WaypointMobility(1, [((0.0, np.inf, 0.0), 0.0), ((1.0, 0.0, 0.0), 0.0)], speed=1.0)

    def test_single_waypoint_is_static(self):
        mobility = WaypointMobility(1_000_005, [((1.5, 2.5, 0.9), 0.0)], speed=1.0)
        np.testing.assert_allclose(mobility.get_pos_at(5e9), [1.5, 2.5, 0.9], atol=1e-12)
        np.testing.assert_allclose(mobility.get_velo_at(5e9), [0.0, 0.0, 0.0], atol=1e-12)

    def test_duplicate_waypoints_do_not_crash(self):
        mobility = WaypointMobility(
            1_000_006,
            [((0.0, 0.0, 0.0), 0.0), ((0.0, 0.0, 0.0), 0.0), ((2.0, 0.0, 0.0), 0.0)],
            speed=1.0)
        np.testing.assert_allclose(mobility.get_pos_at(1e9), [1.0, 0.0, 0.0], atol=1e-12)
        np.testing.assert_allclose(mobility.get_velo_at(1e9), [1.0, 0.0, 0.0], atol=1e-12)

    def test_distance_traveled_straight_path(self):
        mobility = WaypointMobility(
            1_000_008, [((0.0, 0.0, 0.0), 0.0), ((10.0, 0.0, 0.0), 0.0)], speed=1.0)
        self.assertAlmostEqual(mobility.get_distance_traveled(0), 0.0)
        self.assertAlmostEqual(mobility.get_distance_traveled(2_500_000_000), 2.5)
        self.assertAlmostEqual(mobility.get_distance_traveled(10_000_000_000), 10.0)
        # after the last waypoint: no further distance
        self.assertAlmostEqual(mobility.get_distance_traveled(99_000_000_000), 10.0)

    def test_distance_traveled_freezes_during_pauses(self):
        # (0,0,0) -> (3,4,0) at 1 m/s (5 s), 2 s pause, then (3,5,0) (1 s).
        mobility = WaypointMobility(
            1_000_009,
            [((0.0, 0.0, 0.0), 0.0), ((3.0, 4.0, 0.0), 2.0), ((3.0, 5.0, 0.0), 0.0)],
            speed=1.0)
        self.assertAlmostEqual(mobility.get_distance_traveled(5_000_000_000), 5.0)
        # inside the pause: gait phase (and thus distance) is frozen
        self.assertAlmostEqual(mobility.get_distance_traveled(6_000_000_000), 5.0)
        self.assertAlmostEqual(mobility.get_distance_traveled(7_500_000_000), 5.5)
        self.assertAlmostEqual(mobility.get_distance_traveled(8_000_000_000), 6.0)
        self.assertAlmostEqual(mobility.get_distance_traveled(99_000_000_000), 6.0)

    def test_distance_traveled_diagonal(self):
        mobility = WaypointMobility(
            1_000_010, [((0.0, 0.0, 0.0), 0.0), ((3.0, 4.0, 0.0), 0.0)], speed=2.0)
        # 5 m path at 2 m/s: done after 2.5 s
        self.assertAlmostEqual(mobility.get_distance_traveled(1_000_000_000), 2.0)
        self.assertAlmostEqual(mobility.get_distance_traveled(2_500_000_000), 5.0)
        self.assertAlmostEqual(mobility.get_distance_traveled(99_000_000_000), 5.0)


class PassiveObjectValidationTest(unittest.TestCase):
    '''Validation paths of SionnaEnv._init_passive_objects that trigger
    before any mesh/scene access (CPU-only).'''

    def _env(self, mode=server.SionnaEnv.MODE_P2P, node_ids=()):
        env = server.SionnaEnv.__new__(server.SionnaEnv)
        env.mode = mode
        env.node_info = {node_id: object() for node_id in node_ids}
        env.passive_objects = {}
        env._passive_materials = {}
        env._passive_gt_file = None
        env.mobility_history_limit = 1024
        env.MOBILITY_EPS = server.SionnaEnv.MOBILITY_EPS
        return env

    def test_id_range_constant(self):
        self.assertEqual(server.PASSIVE_OBJECT_ID_MIN, 1_000_000)

    def test_id_below_range_rejected(self):
        env = self._env()
        message = _init_msg(passive_messages=[_passive_msg(object_id=999_999)])
        with self.assertRaises(ValueError) as ctx:
            env._init_passive_objects(message, ".")
        self.assertIn("must be >=", str(ctx.exception))

    def test_id_collision_with_node_rejected(self):
        env = self._env(node_ids=(1_000_001,))
        message = _init_msg(passive_messages=[_passive_msg(object_id=1_000_001)])
        with self.assertRaises(ValueError) as ctx:
            env._init_passive_objects(message, ".")
        self.assertIn("collides", str(ctx.exception))

    def test_duplicate_passive_id_rejected(self):
        # Pass 1 validates all IDs before any mesh is loaded (load_mesh runs
        # only in pass 2), so the duplicate is rejected without scene access.
        env = self._env()
        with tempfile.TemporaryDirectory() as scene_dir:
            with open(os.path.join(scene_dir, "dummy.obj"), "w") as handle:
                handle.write("")
            message = _init_msg(passive_messages=[_passive_msg(mesh_file="dummy.obj"),
                                                  _passive_msg(mesh_file="dummy.obj")])
            with self.assertRaises(ValueError) as ctx:
                env._init_passive_objects(message, scene_dir)
        self.assertIn("collides", str(ctx.exception))
        self.assertEqual(env.passive_objects, {})

    def test_missing_mesh_file_rejected(self):
        env = self._env()
        message = _init_msg(passive_messages=[_passive_msg(mesh_file="")])
        with self.assertRaises(ValueError):
            env._init_passive_objects(message, ".")

    def test_mesh_and_animation_mutually_exclusive(self):
        env = self._env()
        passive = _passive_msg(mesh_file="dummy.obj")
        passive.animation.manifest_file = "anim.json"
        message = _init_msg(passive_messages=[passive])
        with self.assertRaises(ValueError) as ctx:
            env._init_passive_objects(message, ".")
        self.assertIn("mesh_file must be empty when animation is set", str(ctx.exception))

    def test_animation_with_explicit_orientation_rejected(self):
        env = self._env()
        passive = _passive_msg(mesh_file="")
        passive.animation.manifest_file = "anim.json"
        passive.orientation.azimuth = 90.0
        message = _init_msg(passive_messages=[passive])
        with self.assertRaises(ValueError) as ctx:
            env._init_passive_objects(message, ".")
        self.assertIn("explicit orientation is not supported", str(ctx.exception))

    def test_animation_manifest_not_found_rejected(self):
        env = self._env()
        passive = _passive_msg(mesh_file="")
        passive.animation.manifest_file = "no_such_manifest.json"
        message = _init_msg(passive_messages=[passive])
        with self.assertRaises(ValueError) as ctx:
            env._init_passive_objects(message, ".")
        self.assertIn("manifest not found", str(ctx.exception))

    def test_nonexistent_mesh_rejected(self):
        env = self._env()
        message = _init_msg(passive_messages=[_passive_msg(mesh_file="does_not_exist.obj")])
        with self.assertRaises(ValueError) as ctx:
            env._init_passive_objects(message, ".")
        self.assertIn("not found", str(ctx.exception))

    def test_lah_mode_rejected(self):
        env = self._env(mode=server.SionnaEnv.MODE_P2MP_LAH)
        message = _init_msg(passive_messages=[_passive_msg()])
        with self.assertRaises(ValueError) as ctx:
            env._init_passive_objects(message, ".")
        self.assertIn("MODE_P2MP_LAH", str(ctx.exception))

    def test_zero_coherence_time_rejected(self):
        env = self._env()
        message = _init_msg(passive_messages=[_passive_msg()], coherence_ms=0)
        with self.assertRaises(ValueError) as ctx:
            env._init_passive_objects(message, ".")
        self.assertIn("coherence", str(ctx.exception))

    def test_no_passive_objects_is_noop(self):
        env = self._env()
        message = _init_msg()
        env._init_passive_objects(message, ".")
        self.assertEqual(env.passive_objects, {})
        self.assertIsNone(env._passive_gt_file)

    def test_invalid_speed_rejected_before_mesh_access(self):
        # Mesh existence is checked before mobility validation; an existing
        # (empty) file passes the existence check, then WaypointMobility
        # rejects the invalid speed before load_mesh() is ever called.
        env = self._env()
        with tempfile.TemporaryDirectory() as scene_dir:
            mesh_path = os.path.join(scene_dir, "dummy.obj")
            with open(mesh_path, "w") as handle:
                handle.write("")
            message = _init_msg(passive_messages=[_passive_msg(mesh_file="dummy.obj", speed=0.0)])
            with self.assertRaises(ValueError) as ctx:
                env._init_passive_objects(message, scene_dir)
            self.assertIn("speed", str(ctx.exception))

    def test_material_resolution(self):
        env = self._env()
        to_float = server.SionnaEnv._scalar_to_float
        material = env._resolve_passive_material("")
        self.assertEqual(material.name, server.HUMAN_BODY_MATERIAL_NAME)
        params = server.HUMAN_BODY_MATERIAL_PARAMS
        self.assertAlmostEqual(to_float(material.relative_permittivity), params["relative_permittivity"])
        self.assertAlmostEqual(to_float(material.conductivity), params["conductivity"])
        self.assertAlmostEqual(to_float(material.thickness), params["thickness"])
        self.assertAlmostEqual(to_float(material.scattering_coefficient), params["scattering_coefficient"])
        # reuse: same instance for the same name
        self.assertIs(env._resolve_passive_material("human_body"), material)
        # ITU building material
        brick = env._resolve_passive_material("brick")
        self.assertIsInstance(brick, server.ITURadioMaterial)
        # unknown material rejected
        with self.assertRaises(ValueError):
            env._resolve_passive_material("cheese foam")

    def test_orientation_conversion(self):
        resolve = server.SionnaEnv._passive_orientation_rad
        self.assertIsNone(resolve(_passive_msg()))
        angles = resolve(_passive_msg(orientation=(90.0, -30.0, 45.0)))
        np.testing.assert_allclose(angles, np.deg2rad([90.0, -30.0, 45.0]))
        with self.assertRaises(ValueError):
            resolve(_passive_msg(orientation=(200.0, 0.0, 0.0)))
        with self.assertRaises(ValueError):
            resolve(_passive_msg(orientation=(0.0, 95.0, 0.0)))

    def test_place_passive_objects_without_objects_is_noop(self):
        env = self._env()
        env._place_passive_objects(0)  # must not raise

    # --- radio-node attachments (Option A) --- #

    @staticmethod
    def _passive_with_attachment(object_id, node_id, offset=(0.3, 0.1, 0.9),
                                 follow_heading=True, mesh_file="dummy.obj"):
        passive = _passive_msg(object_id=object_id, mesh_file=mesh_file)
        attachment = passive.attachments.add()
        attachment.node_id = node_id
        attachment.offset.x, attachment.offset.y, attachment.offset.z = offset
        attachment.follow_heading = follow_heading
        return passive

    def test_attachment_unknown_node_rejected(self):
        # node_info is empty, so any referenced radio node is unknown. Pass 1
        # validates attachments before any mesh is loaded (load_mesh is pass 2).
        env = self._env()
        with tempfile.TemporaryDirectory() as scene_dir:
            with open(os.path.join(scene_dir, "dummy.obj"), "w") as handle:
                handle.write("")
            message = _init_msg(passive_messages=[self._passive_with_attachment(1_000_001, node_id=1)])
            with self.assertRaises(ValueError) as ctx:
                env._init_passive_objects(message, scene_dir)
        self.assertIn("unknown radio node", str(ctx.exception))
        self.assertEqual(env.passive_objects, {})

    def test_attachment_double_attach_rejected(self):
        env = self._env(node_ids=(1,))
        with tempfile.TemporaryDirectory() as scene_dir:
            with open(os.path.join(scene_dir, "dummy.obj"), "w") as handle:
                handle.write("")
            message = _init_msg(passive_messages=[self._passive_with_attachment(1_000_001, node_id=1),
                                                  self._passive_with_attachment(1_000_002, node_id=1)])
            with self.assertRaises(ValueError) as ctx:
                env._init_passive_objects(message, scene_dir)
        self.assertIn("more than one passive object", str(ctx.exception))

    def test_attachment_nonfinite_offset_rejected(self):
        env = self._env(node_ids=(1,))
        with tempfile.TemporaryDirectory() as scene_dir:
            with open(os.path.join(scene_dir, "dummy.obj"), "w") as handle:
                handle.write("")
            message = _init_msg(passive_messages=[
                self._passive_with_attachment(1_000_001, node_id=1, offset=(float("nan"), 0.0, 0.0))])
            with self.assertRaises(ValueError) as ctx:
                env._init_passive_objects(message, scene_dir)
        self.assertIn("offset must be finite", str(ctx.exception))


class PassiveAnimationTest(unittest.TestCase):
    '''Walk-animation manifest loading and gait interpolation math
    (CPU-only, synthetic fixtures).'''

    @staticmethod
    def _load(manifest_path):
        env = server.SionnaEnv.__new__(server.SionnaEnv)
        return server.SionnaEnv._load_passive_animation(env, manifest_path, 1_000_001)

    def test_load_bakes_rotation_and_normalizes(self):
        with tempfile.TemporaryDirectory() as directory:
            manifest = _animation_fixture(directory)
            animation = self._load(manifest)
        frames = animation["frames"]
        self.assertEqual(frames.shape, (3, 5, 3))
        self.assertAlmostEqual(animation["stride_m"], 1.194)
        self.assertEqual(animation["n_frames"], 3)
        self.assertTrue(animation["first_frame"].endswith("frame_0001.ply"))
        # The forward vertex (index 4, exported at y = -1) becomes the
        # max-x vertex in every frame: the +90 degree z-rotation (-Y -> +X)
        # is baked in at load time.
        for frame in frames:
            self.assertEqual(int(np.argmax(frame[:, 0])), 4)
        # Normalization by one constant offset: the mean AABB center over
        # all frames sits at the origin.
        centers = 0.5 * (frames.min(axis=1) + frames.max(axis=1))
        np.testing.assert_allclose(centers.mean(axis=0), 0.0, atol=1e-6)

    def test_manifest_validation(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(ValueError) as ctx:
                self._load(os.path.join(directory, "missing.json"))
            self.assertIn("manifest not found", str(ctx.exception))

        with tempfile.TemporaryDirectory() as directory:
            manifest = _animation_fixture(directory, omit_keys=("stride_per_loop_m",))
            with self.assertRaises(ValueError) as ctx:
                self._load(manifest)
            self.assertIn("lacks required keys", str(ctx.exception))

        with tempfile.TemporaryDirectory() as directory:
            manifest = _animation_fixture(directory, frames_dir="frames/sequence.ply")
            with self.assertRaises(ValueError) as ctx:
                self._load(manifest)
            self.assertIn("frame token", str(ctx.exception))

        with tempfile.TemporaryDirectory() as directory:
            manifest = _animation_fixture(directory, drop_frames=(2,))
            with self.assertRaises(ValueError) as ctx:
                self._load(manifest)
            self.assertIn("frame not found", str(ctx.exception))

        with tempfile.TemporaryDirectory() as directory:
            manifest = _animation_fixture(directory, corrupt_frame=2)
            with self.assertRaises(ValueError) as ctx:
                self._load(manifest)
            self.assertIn("topology differs", str(ctx.exception))

        with tempfile.TemporaryDirectory() as directory:
            manifest = _animation_fixture(directory, stride=0.0)
            with self.assertRaises(ValueError) as ctx:
                self._load(manifest)
            self.assertIn("stride_per_loop_m", str(ctx.exception))

    def test_interpolation_phase_and_wraparound(self):
        # 4 frames, stride 2 m: phase = distance / 2 * 4 = 2 * distance.
        frames = np.arange(4 * 3 * 3, dtype=np.float64).reshape(4, 3, 3)
        interpolate = server.animation_interpolated_vertices
        # distance 0 -> exactly frame 0
        np.testing.assert_allclose(interpolate(frames, 2.0, 0.0), frames[0])
        # distance 0.5 -> phase 1.0 -> exactly frame 1
        np.testing.assert_allclose(interpolate(frames, 2.0, 0.5), frames[1])
        # distance 0.25 -> phase 0.5 -> midpoint of frames 0 and 1
        np.testing.assert_allclose(interpolate(frames, 2.0, 0.25),
                                   0.5 * (frames[0] + frames[1]))
        # one full stride -> back to frame 0 (seamless loop)
        np.testing.assert_allclose(interpolate(frames, 2.0, 2.0), frames[0])
        # several strides later -> same phase
        np.testing.assert_allclose(interpolate(frames, 2.0, 2.0 + 0.5), frames[1])
        # wraparound between the last and the first frame
        np.testing.assert_allclose(interpolate(frames, 2.0, 1.75),
                                   0.5 * (frames[3] + frames[0]))
        # validation
        with self.assertRaises(ValueError):
            interpolate(frames, 0.0, 1.0)
        with self.assertRaises(ValueError):
            interpolate(frames, 2.0, -1.0)
        with self.assertRaises(ValueError):
            interpolate(frames[:1], 2.0, 0.0)

    def test_gait_phase_follows_traveled_distance(self):
        # The gait phase couples to the waypoint distance: identical distance
        # (e.g. during a pause) yields identical vertices; after the pause the
        # phase advances again.
        mobility = WaypointMobility(
            1_000_011,
            [((0.0, 0.0, 0.0), 0.0), ((2.0, 0.0, 0.0), 5.0), ((4.0, 0.0, 0.0), 0.0)],
            speed=1.0)
        frames = np.arange(4 * 3 * 3, dtype=np.float64).reshape(4, 3, 3)
        interpolate = server.animation_interpolated_vertices
        # t = 1 s: 1 m traveled, stride 2 m -> phase 2 -> exactly frame 2
        np.testing.assert_allclose(
            interpolate(frames, 2.0, mobility.get_distance_traveled(1_000_000_000)),
            frames[2])
        # inside the pause (t = 6 s): distance frozen at 2 m -> phase 0
        paused = interpolate(frames, 2.0, mobility.get_distance_traveled(6_000_000_000))
        np.testing.assert_allclose(paused, frames[0])
        # same distance again -> same vertices (no foot slipping)
        np.testing.assert_allclose(
            paused,
            interpolate(frames, 2.0, mobility.get_distance_traveled(6_500_000_000)))
        # after the final waypoint: distance = 4 m = 2 strides -> frame 0
        np.testing.assert_allclose(
            interpolate(frames, 2.0, mobility.get_distance_traveled(99_000_000_000)),
            frames[0])


class PassiveObjectProtoTest(unittest.TestCase):
    def test_passive_objects_and_irs_have_distinct_wire_fields(self):
        message = _init_msg(passive_messages=[_passive_msg(object_id=1_000_007)], node_ids=(1,))
        message.passive_irs.rows = 2
        fields = message.DESCRIPTOR.fields_by_name
        self.assertEqual(fields["passive_irs"].number, 15)
        self.assertEqual(fields["passive_objects"].number, 16)
        parsed = message_pb2.SimInitMessage.FromString(message.SerializeToString())
        self.assertEqual(parsed.passive_irs.rows, 2)
        self.assertEqual(parsed.passive_objects[0].id, 1_000_007)

    def test_round_trip(self):
        message = _init_msg(
            passive_messages=[_passive_msg(
                object_id=1_000_007,
                material="human_body",
                speed=1.5,
                waypoints=((1.0, 2.0, 0.9), (3.0, 2.0, 0.9, 1.5), (3.0, 4.0, 0.9)),
                orientation=(90.0, 0.0, 0.0))],
            node_ids=(1,))
        parsed = message_pb2.SimInitMessage()
        parsed.ParseFromString(message.SerializeToString())

        passive = parsed.passive_objects[0]
        self.assertEqual(passive.id, 1_000_007)
        self.assertEqual(passive.mesh_file, "models/human.obj")
        self.assertEqual(passive.material, "human_body")
        self.assertTrue(passive.align_to_heading)
        self.assertAlmostEqual(passive.mobility.speed, 1.5)
        self.assertEqual(len(passive.mobility.waypoints), 3)
        self.assertAlmostEqual(passive.mobility.waypoints[1].pause_s, 1.5)
        self.assertAlmostEqual(passive.orientation.azimuth, 90.0)

        # WaypointModel is usable inside the NodeInfo model oneof as well.
        node = message.nodes.add()
        node.id = 2
        node.waypoint_model.speed = 0.7
        node.waypoint_model.waypoints.append(_waypoint_msg(0.5, 0.5, 1.0))
        parsed = message_pb2.SimInitMessage()
        parsed.ParseFromString(message.SerializeToString())
        self.assertEqual(parsed.nodes[1].WhichOneof("model"), "waypoint_model")
        self.assertAlmostEqual(parsed.nodes[1].waypoint_model.speed, 0.7)

    def test_round_trip_with_animation(self):
        passive = _passive_msg(object_id=1_000_008, mesh_file="")
        passive.animation.manifest_file = ("models/simple_room/meshes/"
                                           "human_walk/human_walk_animation.json")
        message = _init_msg(passive_messages=[passive], node_ids=(1,))
        parsed = message_pb2.SimInitMessage()
        parsed.ParseFromString(message.SerializeToString())

        serialized = parsed.passive_objects[0]
        self.assertTrue(serialized.HasField("animation"))
        self.assertEqual(serialized.animation.manifest_file,
                         "models/simple_room/meshes/human_walk/"
                         "human_walk_animation.json")
        self.assertEqual(serialized.mesh_file, "")
        # Mobility survives alongside the animation.
        self.assertEqual(len(serialized.mobility.waypoints), 2)
        self.assertAlmostEqual(serialized.mobility.speed, 1.2)
        # Without an animation the field is absent.
        plain = _init_msg(passive_messages=[_passive_msg()], node_ids=(1,))
        parsed = message_pb2.SimInitMessage()
        parsed.ParseFromString(plain.SerializeToString())
        self.assertFalse(parsed.passive_objects[0].HasField("animation"))

    def test_round_trip_with_attachments(self):
        passive = _passive_msg(object_id=1_000_009)
        first = passive.attachments.add()
        first.node_id = 1
        first.offset.x, first.offset.y, first.offset.z = 0.3, 0.1, 0.9
        first.follow_heading = True
        second = passive.attachments.add()
        second.node_id = 2
        second.offset.x, second.offset.y, second.offset.z = -0.2, 0.0, 1.5
        second.follow_heading = False
        message = _init_msg(passive_messages=[passive], node_ids=(1, 2))
        parsed = message_pb2.SimInitMessage()
        parsed.ParseFromString(message.SerializeToString())

        serialized = parsed.passive_objects[0]
        self.assertEqual(len(serialized.attachments), 2)
        self.assertEqual(serialized.attachments[0].node_id, 1)
        self.assertAlmostEqual(serialized.attachments[0].offset.x, 0.3)
        self.assertAlmostEqual(serialized.attachments[0].offset.y, 0.1)
        self.assertAlmostEqual(serialized.attachments[0].offset.z, 0.9)
        self.assertTrue(serialized.attachments[0].follow_heading)
        self.assertEqual(serialized.attachments[1].node_id, 2)
        self.assertAlmostEqual(serialized.attachments[1].offset.x, -0.2)
        self.assertFalse(serialized.attachments[1].follow_heading)
        # Mobility and mesh survive alongside the attachments.
        self.assertEqual(serialized.mesh_file, "models/human.obj")
        self.assertEqual(len(serialized.mobility.waypoints), 2)

    def test_no_attachments_is_empty(self):
        message = _init_msg(passive_messages=[_passive_msg()], node_ids=(1,))
        parsed = message_pb2.SimInitMessage()
        parsed.ParseFromString(message.SerializeToString())
        self.assertEqual(len(parsed.passive_objects[0].attachments), 0)


class AttachedNodePlacementTest(unittest.TestCase):
    '''_place_attached_nodes: the co-moving placement math (Option A).

    Builds the passive-entry structure _init_passive_objects produces and
    checks that an attached radio node lands at parent_pos + R_z(heading)*offset
    with the parent's translational velocity (CPU-only, no scene).'''

    def _env(self):
        env = server.SionnaEnv.__new__(server.SionnaEnv)
        env.MOBILITY_EPS = server.SionnaEnv.MOBILITY_EPS
        env.passive_objects = {}
        env.node_info = {}
        env._passive_gt_file = None
        return env

    def _setup(self, env, offset, follow_heading, node_id=1):
        # Parent walks (0,0,0) -> (10,0,0) -> (10,10,0) at 1 m/s: segment 0
        # heading +x (t in [0,10]), segment 1 heading +y (t in [10,20]).
        parent = WaypointMobility(1_000_001,
                                  [((0.0, 0.0, 0.0), 0.0),
                                   ((10.0, 0.0, 0.0), 0.0),
                                   ((10.0, 10.0, 0.0), 0.0)],
                                  speed=1.0, collect_history=False, history_limit=0)
        env.node_info[node_id] = ConstantMobility(node_id, [0.0, 0.0, 0.0],
                                                  collect_history=False, history_limit=0)
        env.passive_objects[1_000_001] = {
            "mobility": parent,
            "object": None,
            "attachments": [{"node_id": node_id,
                             "offset": np.array(offset, dtype=float),
                             "follow_heading": follow_heading}],
            "last_heading": None,
        }
        return parent

    def test_body_mounted_offset_rotates_with_heading(self):
        env = self._env()
        parent = self._setup(env, offset=(0.5, 0.2, 1.0), follow_heading=True)
        # t=0: heading +x (0 rad), offset unrotated.
        parent.update_to_time(0)
        env._place_attached_nodes(0)
        np.testing.assert_allclose(env.node_info[1].pos, [0.5, 0.2, 1.0], atol=1e-9)
        np.testing.assert_allclose(env.node_info[1].velocity, [1.0, 0.0, 0.0], atol=1e-9)
        # t=15s: segment 1, heading +y (pi/2); parent at (10,5,0).
        # R(pi/2)*(0.5,0.2,1.0) = (-0.2,0.5,1.0) -> phone at (9.8,5.5,1.0).
        parent.update_to_time(15 * 10**9)
        env._place_attached_nodes(15 * 10**9)
        np.testing.assert_allclose(env.node_info[1].pos, [9.8, 5.5, 1.0], atol=1e-9)
        np.testing.assert_allclose(env.node_info[1].velocity, [0.0, 1.0, 0.0], atol=1e-9)

    def test_fixed_offset_does_not_rotate(self):
        env = self._env()
        parent = self._setup(env, offset=(0.5, 0.2, 1.0), follow_heading=False)
        parent.update_to_time(15 * 10**9)
        env._place_attached_nodes(15 * 10**9)
        # Fixed world offset regardless of heading: (10,5,0) + (0.5,0.2,1.0).
        np.testing.assert_allclose(env.node_info[1].pos, [10.5, 5.2, 1.0], atol=1e-9)

    def test_heading_retained_when_stationary(self):
        env = self._env()
        parent = self._setup(env, offset=(0.5, 0.2, 1.0), follow_heading=True)
        # Move through the +y segment so the retained heading is pi/2 ...
        parent.update_to_time(15 * 10**9)
        env._place_attached_nodes(15 * 10**9)
        # ... then come to rest after the final waypoint (t=20s).
        parent.update_to_time(25 * 10**9)
        env._place_attached_nodes(25 * 10**9)
        np.testing.assert_allclose(env.node_info[1].velocity, [0.0, 0.0, 0.0], atol=1e-9)
        # Parent at (10,10,0), heading still pi/2 -> (9.8,10.5,1.0).
        np.testing.assert_allclose(env.node_info[1].pos, [9.8, 10.5, 1.0], atol=1e-9)

    def test_place_attached_nodes_without_objects_is_noop(self):
        env = self._env()
        env._place_attached_nodes(0)  # must not raise

    def test_attached_node_ground_truth_row(self):
        # The attached node's true trajectory is recorded in the passive GT
        # CSV keyed by its radio node id, so offline analysis can overlay it
        # without re-deriving the heading rotation (the ns-3-side position
        # feedback is position-only and tied to channel computations).
        env = self._env()
        parent = self._setup(env, offset=(0.5, 0.2, 1.0), follow_heading=True)
        env._passive_gt_file = io.StringIO()
        # t=15s: segment 1, heading +y (pi/2); parent at (10,5,0), phone at
        # (9.8,5.5,1.0) with the parent's translational velocity (0,1,0).
        parent.update_to_time(15 * 10**9)
        env._place_attached_nodes(15 * 10**9)
        rows = [line for line in env._passive_gt_file.getvalue().splitlines() if line]
        self.assertEqual(len(rows), 1)
        fields = rows[0].split(",")
        self.assertEqual(int(fields[0]), 15 * 10**9)          # time_ns
        self.assertEqual(int(fields[1]), 1)                    # radio node id (< 1e6)
        np.testing.assert_allclose([float(v) for v in fields[2:5]],
                                   [9.8, 5.5, 1.0], atol=1e-6)
        np.testing.assert_allclose([float(v) for v in fields[5:8]],
                                   [0.0, 1.0, 0.0], atol=1e-6)


class RadioNodeWaypointMobilityTest(unittest.TestCase):
    '''Option C: a radio node with NodeInfo.WaypointModel is simulated
    server-side by WaypointMobility and advanced by _update_nodes_to_time
    (CPU-only, no scene).'''

    def _env(self):
        env = server.SionnaEnv.__new__(server.SionnaEnv)
        env.node_info = {}
        env.node_orientations = {}
        env.absolute_time_mobility = False
        env.equidistant_walk_steps = 0
        env.sim_time = 0
        env.mobility_history_limit = 1024
        return env

    @staticmethod
    def _waypoint_node_msg(node_id=1):
        message = message_pb2.SimInitMessage()
        node = message.nodes.add()
        node.id = node_id
        node.waypoint_model.speed = 1.0
        node.waypoint_model.waypoints.append(_waypoint_msg(0.0, 0.0, 0.0))
        node.waypoint_model.waypoints.append(_waypoint_msg(10.0, 0.0, 0.0))
        return message

    def test_init_creates_waypoint_mobility(self):
        env = self._env()
        env._init_mobility(self._waypoint_node_msg())
        mobility = env.node_info[1]
        self.assertIsInstance(mobility, WaypointMobility)
        np.testing.assert_allclose(mobility.pos, [0.0, 0.0, 0.0])
        self.assertAlmostEqual(mobility.speed, 1.0)

    def test_update_nodes_to_time_advances_waypoint_node(self):
        env = self._env()
        env._init_mobility(self._waypoint_node_msg())
        env._update_nodes_to_time(5 * 10**9, [1])
        mobility = env.node_info[1]
        np.testing.assert_allclose(mobility.pos, [5.0, 0.0, 0.0], atol=1e-9)
        np.testing.assert_allclose(mobility.velocity, [1.0, 0.0, 0.0], atol=1e-9)
        # Past the motion end the node stays put.
        env._update_nodes_to_time(15 * 10**9, [1])
        np.testing.assert_allclose(mobility.pos, [10.0, 0.0, 0.0], atol=1e-9)
        np.testing.assert_allclose(mobility.velocity, [0.0, 0.0, 0.0], atol=1e-9)

    def test_invalid_waypoint_node_rejected(self):
        env = self._env()
        message = message_pb2.SimInitMessage()
        node = message.nodes.add()
        node.id = 1
        node.waypoint_model.speed = 0.0  # invalid: must be > 0
        node.waypoint_model.waypoints.append(_waypoint_msg(0.0, 0.0, 0.0))
        with self.assertRaises(ValueError) as ctx:
            env._init_mobility(message)
        self.assertIn("Node 1", str(ctx.exception))


@dataclass
class PassiveRecoveryFactory(SessionFactory):
    gt_path: str = ""
    fault_marker: str = ""

    def __call__(self):
        os.environ["NS3SIONNA_PASSIVE_GT_CSV"] = self.gt_path
        env = server.SionnaEnv(self.model_folder, rt_fast=True, VERBOSE=False)
        env.rt_samples_per_src = 16
        compute = env.compute_cfr

        def compute_with_fault(request, reply):
            compute(request, reply)
            if self.fault_marker and request.time == 1_500_000_000:
                marker = Path(self.fault_marker)
                if not marker.exists():
                    marker.touch()
                    # The failed request has already written two GT rows.
                    raise RuntimeError("OptiX test: module compilation failed")

        env.compute_cfr = compute_with_fault
        return self._dispatch_for_env(env)


class PassiveRecoveryTest(unittest.TestCase):
    def test_recovers_animated_attachment_and_truncates_unacknowledged_gt(self):
        models = Path(__file__).resolve().parents[1] / "models"
        init = _init_msg(node_ids=(0, 1), mode=server.SionnaEnv.MODE_P2P, coherence_ms=1)
        init.scene_fname = "simple_room/simple_room.xml"
        init.time_evo_model = "position"
        init.seed = 1
        init.frequency, init.channel_bw, init.fft_size, init.subcarrier_spacing = 5210, 20, 256, 78125
        for node in init.nodes:
            pos = node.constant_position_model.position
            pos.x, pos.y, pos.z = 1 + node.id, 1.5, 1.0
        passive = init.passive_objects.add()
        passive.CopyFrom(_passive_msg(mesh_file="", speed=1, waypoints=(
            (2.1, 2.0, 0.86), (2.1, 3.0, 0.86, 1), (2.5, 3.0, 0.86))))
        passive.animation.manifest_file = "meshes/human_walk/human_walk_animation.json"
        attachment = passive.attachments.add(node_id=1, follow_heading=True)
        attachment.offset.x = 0.3

        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            def run(name, fault):
                gt = directory / (name + ".csv")
                factory = PassiveRecoveryFactory(str(models), True, mobility_checkpoint=None,
                                                 gt_path=str(gt), fault_marker=fault)
                session = IsolatedSession(factory, timeout=30, max_journal_bytes=1_000_000)
                router = SessionRouter(lambda: session, max_sessions=1, idle_timeout=60)
                peer = b"passive-recovery-test"
                try:
                    ack = router.dispatch(peer, message_pb2.Wrapper(sim_init_msg=init).SerializeToString())
                    self.assertTrue(ack.sim_ack.no_error, ack.sim_ack.error_msg)
                    self.assertTrue(ack.sim_ack.passive_objects_configured)
                    results = []
                    for time in (500_000_000, 1_500_000_000, 2_200_000_000):
                        request = message_pb2.ChannelStateRequest(tx_node=0, rx_node=1, time=time)
                        wire = message_pb2.Wrapper(channel_state_request=request).SerializeToString()
                        reply = router.dispatch(peer, wire)
                        self.assertTrue(reply.HasField("channel_state_response"), reply)
                        results.append(reply)
                    return results, gt.read_text().splitlines(), session.worker.restarts
                finally:
                    if peer in router.sessions:
                        router.close(peer, "test-complete")
                    else:
                        session.release()

            steady, steady_gt, no_restarts = run("control", "")
            recovered, recovered_gt, restarts = run("recovery", str(directory / "fault"))
            self.assertEqual(no_restarts, 0)
            self.assertEqual(restarts, 1)
            for actual, expected in zip(recovered, steady, strict=True):
                actual_link = actual.channel_state_response.csi[0].rx_nodes[0]
                expected_link = expected.channel_state_response.csi[0].rx_nodes[0]
                # RT kernels can vary by a few floating-point ULPs across processes.
                np.testing.assert_allclose(actual_link.csi_real, expected_link.csi_real,
                                           rtol=1e-4, atol=1e-5)
                np.testing.assert_allclose(actual_link.csi_imag, expected_link.csi_imag,
                                           rtol=1e-4, atol=1e-5)
                self.assertAlmostEqual(actual_link.wb_loss, expected_link.wb_loss, places=4)
                for field in ("csi_real", "csi_imag", "wb_loss"):
                    actual_link.ClearField(field)
                    expected_link.ClearField(field)
                self.assertEqual(actual, expected)
            self.assertEqual(recovered_gt, steady_gt)
            self.assertEqual(len(recovered_gt), 7)
            pause = recovered[1].channel_state_response.csi[0].rx_nodes[0].position
            np.testing.assert_allclose([pause.x, pause.y, pause.z], [2.1, 3.3, .86], atol=1e-8)


if __name__ == "__main__":
    unittest.main()
