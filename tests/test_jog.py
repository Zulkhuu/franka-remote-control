from dataclasses import replace
from contextlib import redirect_stderr, redirect_stdout
import io
import math
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
import rpyc
from rpyc.utils.server import ThreadedServer
from scipy.spatial.transform import Rotation
from viser.transforms import SO3

from cartesian_jog import main, parse_args
from jog_pose import ARM_JOINTS, FLANGE, Fr3Model, Home, Jog, VelocityJog, Workspace, native_pose, rigid_transform, viser_pose
from jog_robot import HOLD_TIMEOUT, IDLE_SPEED, MockRobot, RemoteRobot, RobotWorker, RPC_TIMEOUT, STATE_MAX_AGE


class PoseTests(unittest.TestCase):
    def test_home_uses_lower_slider_fraction(self):
        self.assertAlmostEqual(Home(20, 5).dynamics, 0.05)
        self.assertAlmostEqual(Home(10.05, 5).dynamics, 0.03)
        self.assertAlmostEqual(Home(20, 2.55).dynamics, 0.03)
        self.assertAlmostEqual(Home(20, 0.1).dynamics, 0.01)
        for axis, limit in ((0, 20), (3, 5)):
            VelocityJog(axis, 1, limit, "Base", 0.05).target(np.eye(4), 2 * HOLD_TIMEOUT)
            with self.assertRaises(ValueError):
                VelocityJog(axis, 1, limit + 0.1, "Base", 0.05).validate()

    def setUp(self):
        self.pose = np.eye(4)
        self.pose[:3, :3] = Rotation.from_euler("z", 90, degrees=True).as_matrix()
        self.pose[:3, 3] = (0.3, -0.1, 0.4)

    def test_base_and_tool_translation(self):
        for frame, delta in [("Base", (0.01, 0, 0)), ("Tool", (0, 0.01, 0))]:
            moved = Jog(0, 1, 10, frame, 0.05).target(self.pose)
            np.testing.assert_allclose(moved[:3, 3] - self.pose[:3, 3], delta, atol=1e-12)
            np.testing.assert_array_equal(moved[:3, :3], self.pose[:3, :3])

    def test_base_and_tool_rotation(self):
        current = self.pose[:3, :3]
        increment = Rotation.from_euler("x", -2, degrees=True).as_matrix()
        for frame, expected in [("Base", increment @ current), ("Tool", current @ increment)]:
            moved = Jog(3, -1, 2, frame, 0.05).target(self.pose)
            np.testing.assert_array_equal(moved[:3, 3], self.pose[:3, 3])
            np.testing.assert_allclose(moved[:3, :3], expected, atol=1e-12)

    def test_quaternion_conventions(self):
        xyz, xyzw = native_pose(self.pose)
        self.assertEqual(xyz, (0.3, -0.1, 0.4))
        half = math.sqrt(0.5)
        np.testing.assert_allclose(xyzw, (0, 0, half, half), atol=1e-12)
        _, wxyz = viser_pose(self.pose)
        np.testing.assert_allclose(wxyz, (half, 0, 0, half), atol=1e-12)
        np.testing.assert_allclose(SO3(np.array(wxyz)).as_matrix(), self.pose[:3, :3], atol=1e-12)

    def test_reject_invalid_pose_step_and_workspace(self):
        self.pose[0, 3] = np.nan
        with self.assertRaises(ValueError):
            rigid_transform(self.pose)
        for jog in (Jog(5, 1, 3.1, "Base", 0.05), Jog(0, 1, float("nan"), "Tool", 0.05),
                    Jog(0, 1, 1, "Base", 0.2), Jog(0, 1, 10.1, "Base", 0.05)):
            with self.assertRaises(ValueError):
                jog.validate()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "workspace.toml"
            path.write_text("min_m = [1, 2, 3]\nmax_m = [1, 3, 4]\n")
            with self.assertRaises(ValueError):
                Workspace.load(path)

    def test_cli_inline_bounds_use_the_workspace_validator(self):
        lower = ["--workspace-min-m", "0.35", "-0.05", "0.25"]
        upper = ["--workspace-max-m", "0.45", "0.05", "0.35"]
        _, workspace = parse_args(lower + upper)
        self.assertFalse(workspace.contains(self.pose))
        np.testing.assert_allclose(workspace.lower, [0.35, -0.05, 0.25])
        np.testing.assert_allclose(workspace.upper, [0.45, 0.05, 0.35])
        invalid_upper = ["--workspace-max-m", "0.34", "0.05", "0.35"]
        for bounds in (lower, lower + invalid_upper, lower + upper + ["--workspace", "workspace.toml"]):
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parse_args(bounds)

    def test_physical_workspace_defaults_and_overrides(self):
        with tempfile.TemporaryDirectory() as directory:
            default_path = Path(directory) / "workspace.toml"
            other_path = Path(directory) / "other.toml"
            with patch("cartesian_jog.DEFAULT_WORKSPACE", default_path):
                self.assertIsNone(parse_args([])[1])
                default_path.write_text("min_m = [0.35, -0.05, 0.25]\nmax_m = [0.45, 0.05, 0.35]\n")
                args, workspace = parse_args([])
                self.assertTrue(args.physical)
                np.testing.assert_allclose(workspace.upper, [0.45, 0.05, 0.35])
                legacy = ["--physical", "--confirm-existing-franky-collision-defaults"]
                np.testing.assert_allclose(parse_args(legacy)[1].upper, workspace.upper)

                args, workspace = parse_args(["--save-workspace"])
                self.assertFalse(args.physical)
                np.testing.assert_allclose(workspace.upper, [0.45, 0.05, 0.35])
                self.assertIsNone(parse_args(["--monitor-only"])[1])
                args, workspace = parse_args(["--mock"])
                self.assertFalse(args.physical)
                self.assertIsNone(workspace)

                override = ["--workspace", str(other_path)]
                with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    parse_args(override)
                other_path.write_text("min_m = [0.35, -0.05, 0.25]\nmax_m = [0.50, 0.10, 0.40]\n")
                np.testing.assert_allclose(parse_args(override)[1].upper, [0.50, 0.10, 0.40])

                default_path.write_text("min_m = [1, 2, 3]\nmax_m = [1, 3, 4]\n")
                with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    parse_args([])
                np.testing.assert_allclose(parse_args(override)[1].upper, [0.50, 0.10, 0.40])

    def test_save_workspace_offline_and_reuse_validated_bounds(self):
        save = ["--save-workspace", "--workspace-min-m", "0.35", "-0.05", "0.25",
                "--workspace-max-m", "0.45", "0.05", "0.35"]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / ".jog-workspace.json"
            with (patch("cartesian_jog.SAVED_WORKSPACE", path),
                  patch("cartesian_jog.DEFAULT_WORKSPACE", Path(directory) / "workspace.toml")):
                with patch.object(sys, "argv", ["cartesian_jog.py", *save]), redirect_stdout(io.StringIO()):
                    with patch("cartesian_jog.RemoteRobot") as remote, patch("cartesian_jog.viser.ViserServer") as server:
                        main()
                        remote.assert_not_called()
                        server.assert_not_called()
                _, bounds = parse_args(["--saved-workspace"])
                np.testing.assert_allclose(bounds.lower, [0.35, -0.05, 0.25])
                np.testing.assert_allclose(bounds.upper, [0.45, 0.05, 0.35])
                self.assertIsNone(parse_args([])[1])
                with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    parse_args(["--saved-workspace", "--no-hand"])
                path.write_text(path.read_text().replace("0.45", "Infinity"))
                with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    parse_args(["--saved-workspace"])

    def test_official_fr3_joint_map_and_mimic(self):
        model = Fr3Model(hand=True)
        self.assertEqual(model.names[:7], ARM_JOINTS)
        q = np.array([0, -0.45, 0, -2.1, 0, 1.65, np.pi / 4])
        model.urdf.update_cfg(model.configuration(q, 0.04))
        np.testing.assert_allclose(model.urdf.cfg, [*q, 0.02])
        for link in ("fr3_leftfinger", "fr3_rightfinger"):
            transform = model.urdf.get_transform(link, "fr3_hand")
            self.assertAlmostEqual(abs(transform[1, 3]), 0.02)
        np.testing.assert_allclose(model.nominal_offset[:3, 3], (0, 0, 0.1034))
        np.testing.assert_allclose(model.nominal_offset[:3, :3],
                                   Rotation.from_euler("z", -45, degrees=True).as_matrix(), atol=1e-12)
        np.testing.assert_allclose(model.fk(q), model.flange_pose() @ model.nominal_offset)
        bare = Fr3Model(hand=False)
        self.assertEqual(bare.ee, FLANGE)
        np.testing.assert_allclose(bare.fk(q), model.flange_pose(), atol=1e-12)


class WorkerTests(unittest.TestCase):
    def wait_for(self, condition):
        deadline = time.monotonic() + 3
        while not condition() and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertTrue(condition())

    def test_serial_jog_disconnect_and_reenable(self):
        robot = MockRobot(hand=True)
        worker = RobotWorker(lambda _: robot, None, 25, True)
        self.addCleanup(worker.close)
        worker.connected(1)
        self.wait_for(lambda: worker.view().connection == "Connected")
        jog = Jog(0, 1, 1, "Base", 0.05)
        worker.submit(1, jog)
        self.assertIsNone(worker.view().target)
        worker.enable(1)
        worker.submit(1, jog)
        worker.submit(1, Jog(1, 1, 1, "Base", 0.05))
        self.wait_for(lambda: worker.view().sample.mode == "Move")
        target = worker.view().target
        worker.disconnected(1)
        self.wait_for(lambda: worker.view().status == "stopped")
        worker.connected(2)
        worker.submit(2, jog)
        self.assertIs(worker.view().target, target)
        self.assertIsNone(worker.view().owner)
        worker.enable(2)
        worker.submit(2, jog)
        self.wait_for(lambda: worker.view().target is not target and worker.view().status == "idle")
        np.testing.assert_allclose(worker.view().sample.pose, worker.view().target, atol=1e-4)

    def test_workspace_rejects_the_target(self):
        robot = MockRobot(hand=False)
        initial = robot.sample().pose[:3, 3]
        workspace = Workspace(initial - 0.0005, initial + 0.0005)
        worker = RobotWorker(lambda _: robot, workspace, 25, False)
        self.addCleanup(worker.close)
        worker.connected(1)
        self.wait_for(lambda: worker.view().connection == "Connected")
        worker.enable(1)
        worker.submit(1, Jog(0, 1, 1, "Base", 0.05))
        self.wait_for(lambda: "outside" in worker.view().message)
        self.assertIsNone(worker.view().target)

    def test_held_jog_renews_and_stops_on_release_or_missing_updates(self):
        robot = MockRobot(hand=False)
        worker = RobotWorker(lambda _: robot, None, 25, False)
        self.addCleanup(worker.close)
        worker.connected(1)
        self.wait_for(lambda: worker.view().connection == "Connected")
        initial_x = worker.view().sample.pose[0, 3]
        worker.enable(1)
        jog = VelocityJog(0, 1, 1, "Base", 0.05)
        with patch.object(robot, "drive", wraps=robot.drive) as drive:
            for _ in range(9):
                worker.hold(1, jog)
                time.sleep(0.06)
            self.assertGreater(drive.call_count, 2)
            self.assertEqual(worker.view().held, (0, 1))
            worker.release(1, 0, 1)
            self.wait_for(lambda: worker.view().status == "idle" and worker.view().sample.idle)
            self.assertEqual(worker.view().owner, 1)
            self.assertIsNone(worker.view().held)
            moved_x = worker.view().sample.pose[0, 3] - initial_x
            self.assertGreater(moved_x, 0.0003)
            self.assertLess(moved_x, 0.0008)

            worker.hold(1, jog)
            self.wait_for(lambda: worker.view().sample.mode == "Move")
            self.wait_for(lambda: worker.view().status == "stopped")
            self.assertIsNone(worker.view().owner)
            self.assertIsNone(worker.view().held)
            self.assertIn("timed out", worker.view().message)

    def test_home_moves_to_the_libfranka_example_joint_configuration(self):
        robot = MockRobot(hand=False)
        initial = robot.sample().pose
        expected_joints = np.deg2rad([0, -45, 0, -135, 0, 90, 45])
        home_pose = robot.model.fk(expected_joints)
        workspace = Workspace(np.minimum(initial[:3, 3], home_pose[:3, 3]) - 0.05,
                              np.maximum(initial[:3, 3], home_pose[:3, 3]) + 0.05)
        worker = RobotWorker(lambda _: robot, workspace, 25, False, require_workspace=True)
        self.addCleanup(worker.close)
        worker.connected(1)
        self.wait_for(lambda: worker.view().connection == "Connected")
        worker.submit_home(1)
        self.assertIsNone(worker.view().target)
        worker.enable(1)
        worker.submit(1, Jog(0, 1, 10, "Base", 0.05))
        self.wait_for(lambda: worker.view().target is not None and worker.view().status == "idle")
        moved = worker.view().target
        np.testing.assert_allclose(moved[:3, 3] - initial[:3, 3], [0.01, 0, 0], atol=1e-12)
        worker.stop(1)
        worker.submit_home(1)
        self.assertIs(worker.view().target, moved)
        worker.enable(1)
        worker.submit_home(1)
        self.wait_for(lambda: (view := worker.view()).target is not moved and view.status == "idle" and view.sample.idle)
        self.assertEqual(worker.view().last_request, "Home")
        np.testing.assert_allclose(worker.view().target, home_pose, atol=1e-8)
        np.testing.assert_allclose(worker.view().sample.q, expected_joints, atol=1e-12)

    def test_physical_jog_waits_for_stationary_state_without_disarming(self):
        class SettlingRobot(MockRobot):
            settling_mode = None
            reported_error = False

            def sample(self):
                sample = super().sample()
                if sample.idle and self.settling_mode is not None:
                    sample = replace(sample, mode=self.settling_mode, dq=np.full(7, 2 * IDLE_SPEED))
                return replace(sample, errors=self.reported_error)

        robot = SettlingRobot(hand=False)
        initial = robot.sample().pose[:3, 3]
        workspace = Workspace(initial - 0.01, initial + 0.01)
        worker = RobotWorker(lambda _: robot, workspace, 25, False, require_workspace=True)
        self.addCleanup(worker.close)
        worker.connected(1)
        self.wait_for(lambda: worker.view().connection == "Connected")
        worker.enable(1)
        jog = Jog(0, 1, 1, "Base", 0.05)
        with patch.object(robot, "start", wraps=robot.start) as start:
            worker.submit(1, jog)
            self.wait_for(lambda: worker.view().sample.mode == "Move")
            target = worker.view().target
            robot.settling_mode = "Move"
            self.wait_for(lambda: worker.view().status == "waiting")
            self.assertEqual(worker.view().owner, 1)

            robot.settling_mode = "Idle"
            self.wait_for(lambda: worker.view().sample.mode == "Idle")
            self.assertEqual(worker.view().status, "waiting")
            worker.submit(1, jog)
            robot.settling_mode = None
            self.wait_for(lambda: worker.view().status == "idle")
            start.assert_called_once()
            worker.submit(1, jog)
            self.wait_for(lambda: worker.view().target is not target and worker.view().status == "idle")
            self.assertEqual(start.call_count, 2)

        robot.reported_error = True
        self.wait_for(lambda: worker.view().status == "disabled")
        self.assertIsNone(worker.view().owner)
        self.assertEqual(worker.view().message, "Robot reports active errors")

    def test_physical_monitor_rejects_motion_without_a_workspace(self):
        class SlowState(MockRobot):
            def sample(self):
                sample = super().sample()
                time.sleep(STATE_MAX_AGE + 0.05)
                return sample

        robot = SlowState(hand=False)
        with patch.object(robot, "start") as start, patch.object(robot, "stop") as stop:
            worker = RobotWorker(lambda _: robot, None, 25, False, require_workspace=True)
            self.addCleanup(worker.close)
            worker.connected(1)
            self.wait_for(lambda: worker.view().connection == "Delayed telemetry")
            self.assertIsNotNone(worker.view().sample)
            self.assertGreater(worker.view().state_read_ms, STATE_MAX_AGE * 1000)
            worker.enable(1)
            worker.submit(1, Jog(0, 1, 1, "Base", 0.05))
            worker.stop(1)
            self.assertFalse(worker.jog_available)
            self.assertIsNone(worker.view().owner)
            self.assertIsNone(worker.view().target)
            self.assertEqual(worker.view().status, "disabled")
            worker.close()
            start.assert_not_called()
            stop.assert_not_called()

    def test_slow_read_keeps_idle_jogging_armed_and_faults_during_motion(self):
        class LateState(MockRobot):
            delay_next = False

            def sample(self):
                sample = super().sample()
                if self.delay_next:
                    self.delay_next = False
                    time.sleep(STATE_MAX_AGE + 0.05)
                return sample

        robot = LateState(hand=False)
        worker = RobotWorker(lambda _: robot, None, 25, False)
        self.addCleanup(worker.close)
        worker.connected(1)
        self.wait_for(lambda: worker.view().connection == "Connected")
        worker.enable(1)
        robot.delay_next = True
        self.wait_for(lambda: worker.view().connection == "Delayed telemetry")
        self.assertEqual(worker.view().owner, 1)
        self.wait_for(lambda: worker.view().connection == "Connected")
        worker.submit(1, Jog(0, 1, 1, "Base", 0.01))
        self.wait_for(lambda: worker.view().sample.mode == "Move")
        with patch.object(robot, "stop", wraps=robot.stop) as stop:
            with self.assertLogs("jog_robot", "ERROR"):
                robot.delay_next = True
                self.wait_for(lambda: stop.called)
            self.assertIn("Robot state read took", worker.view().message)
            self.assertEqual(worker.view().status, "error")
            self.assertIsNone(worker.view().owner)

    def test_physical_jog_accepts_slow_reads_with_repeated_timestamps(self):
        class SlowRepeatedState(MockRobot):
            def sample(self):
                return replace(super().sample(), robot_ms=1)

            def sample_active(self):
                sample = self.sample()
                time.sleep(STATE_MAX_AGE + 0.05)
                return sample

        robot = SlowRepeatedState(hand=False)
        initial = robot.sample().pose[:3, 3]
        workspace = Workspace(initial - 0.01, initial + 0.01)
        worker = RobotWorker(lambda _: robot, workspace, 25, False, require_workspace=True)
        self.addCleanup(worker.close)
        worker.connected(1)
        self.wait_for(lambda: worker.view().connection == "Connected")
        worker.enable(1)
        worker.submit(1, Jog(0, 1, 1, "Base", 0.01))
        self.wait_for(lambda: (view := worker.view()).sample is not None and view.sample.mode == "Move"
                      and view.state_read_ms > STATE_MAX_AGE * 1000)
        self.assertEqual(worker.view().owner, 1)
        self.assertEqual(worker.view().status, "moving")
        worker.stop(1)
        self.wait_for(lambda: worker.view().status == "stopped")

    def test_async_exception_is_latched(self):
        class FailingMotion(MockRobot):
            fail = False

            def finished(self):
                if self.fail:
                    self.fail = False
                    raise RuntimeError("test asynchronous motion error")
                return super().finished()

        robot = FailingMotion(hand=False)
        worker = RobotWorker(lambda _: robot, None, 25, False)
        self.addCleanup(worker.close)
        worker.connected(1)
        self.wait_for(lambda: worker.view().connection == "Connected")
        worker.enable(1)
        jog = Jog(0, 1, 1, "Base", 0.05)
        worker.submit(1, jog)
        self.wait_for(lambda: worker.view().target is not None)
        with self.assertLogs("jog_robot", "ERROR"):
            robot.fail = True
            self.wait_for(lambda: worker.view().status == "error")
        self.assertIn("test asynchronous motion error", worker.view().message)
        worker.enable(1)
        self.assertIsNone(worker.view().owner)

    def test_dispatch_timeout_disarms_and_requests_stop_without_retry(self):
        class UnconfirmedMotion(MockRobot):
            def start(self, *args, **kwargs):
                super().start(*args, **kwargs)
                raise TimeoutError("Jog dispatch timed out")

        robot = UnconfirmedMotion(hand=False)
        worker = RobotWorker(lambda _: robot, None, 25, False)
        self.addCleanup(worker.close)
        worker.connected(1)
        self.wait_for(lambda: worker.view().connection == "Connected")
        worker.enable(1)
        with patch.object(robot, "start", wraps=robot.start) as start, patch.object(robot, "stop", wraps=robot.stop) as stop:
            with self.assertLogs("jog_robot", "ERROR"):
                worker.submit(1, Jog(0, 1, 1, "Base", 0.01))
                self.wait_for(lambda: stop.called)
            start.assert_called_once()
        self.assertEqual(worker.view().status, "error")
        self.assertIsNone(worker.view().owner)
        self.assertIn("Jog dispatch timed out", worker.view().message)

    def test_frozen_timestamp_disarms_and_requests_stop(self):
        class StaleState(MockRobot):
            freeze = False
            last_stamp = None
            stops = 0

            def sample(self):
                sample = super().sample()
                if self.freeze:
                    return replace(sample, robot_ms=self.last_stamp)
                self.last_stamp = sample.robot_ms
                return sample

            def stop(self):
                self.stops += 1
                super().stop()

        robot = StaleState(hand=False)
        worker = RobotWorker(lambda _: robot, None, 25, False)
        self.addCleanup(worker.close)
        worker.connected(1)
        self.wait_for(lambda: worker.view().connection == "Connected")
        worker.enable(1)
        worker.submit(1, Jog(0, 1, 1, "Base", 0.01))
        self.wait_for(lambda: worker.view().sample.mode == "Move")
        with self.assertLogs("jog_robot", "ERROR"):
            robot.freeze = True
            self.wait_for(lambda: robot.stops == 1)
        self.assertIsNone(worker.view().owner)
        self.assertIsNone(worker.view().sample)
        self.assertEqual(worker.view().status, "error")
        self.assertIn("timestamp stopped advancing", worker.view().message)


class ProxyTests(unittest.TestCase):
    def test_real_client_serializes_local_mock_service_values(self):
        class Affine:
            def __init__(self, xyz, xyzw=None):
                if xyzw is None:
                    self.matrix = np.array(xyz)
                    return
                self.matrix = np.eye(4)
                self.matrix[:3, :3] = Rotation.from_quat(xyzw).as_matrix()
                self.matrix[:3, 3] = xyz

        class Errors:
            joint_reflex = property(lambda self: False)

        class Gripper:
            read_delay = 0.0

            @property
            def width(self):
                time.sleep(self.read_delay)
                return 0.04

        class Robot:
            read_delay = 0.0
            motion_reply_delay = 0.0
            advance_stamp = True
            next_xyz = None
            home_xyz = (0.38, 0.1, 0.3)
            latest_waypoints = None

            def __init__(self, addr, relative_dynamics_factor, realtime_config):
                if (addr, relative_dynamics_factor, realtime_config) != ("mock-only", 0.05, "enforce"):
                    raise AssertionError("Local mock service received unexpected robot settings")
                pose = Affine((0.4, 0.1, 0.3), (0, 0, 0, 1))
                self.stamp = 1000
                self._state = SimpleNamespace(time=SimpleNamespace(to_msec=lambda: self.stamp),
                                              robot_mode="RobotMode.Idle", current_errors=Errors(),
                                              q=np.zeros(7), dq=np.zeros(7), O_T_EE=pose,
                                              F_T_EE=pose, EE_T_K=Affine(np.eye(4)), O_F_ext_hat_K=np.zeros(6))
                self.model = SimpleNamespace(pose=self.pose_at_joints)
                self.moving = False
                self.motion_type = None

            def pose_at_joints(self, frame, q, flange_to_ee, ee_to_stiffness):
                if (frame != "ee" or flange_to_ee is not self._state.F_T_EE
                        or ee_to_stiffness is not self._state.EE_T_K):
                    raise AssertionError("Incorrect frame or offsets for the home pose")
                np.testing.assert_allclose(q, np.deg2rad([0, -45, 0, -135, 0, 90, 45]), atol=1e-12)
                return Affine(self.home_xyz, (0, 0, 0, 1))

            @property
            def state(self):
                time.sleep(self.read_delay)
                if self.advance_stamp:
                    self.stamp += 1
                if self.next_xyz is not None:
                    self._state.O_T_EE = Affine(self.next_xyz, (0, 0, 0, 1))
                    Robot.next_xyz = None
                return self._state

            def move(self, motion, asynchronous):
                if not asynchronous:
                    raise AssertionError("Expected a nonblocking move")
                if motion is None or isinstance(motion, str):
                    expected_stop = {"joint": "joint stop", "velocity": "velocity stop"}.get(self.motion_type)
                    if motion != expected_stop:
                        raise AssertionError("Stop command must match the active motion type")
                    self.moving = False
                    return
                self.moving = True
                if isinstance(motion, tuple):
                    self.motion_type, values = motion
                    if self.motion_type == "joint":
                        self._state.q = values
                        self._state.O_T_EE = self.model.pose("ee", values, self._state.F_T_EE, self._state.EE_T_K)
                    else:
                        Robot.latest_waypoints = values
                else:
                    self.motion_type = "cartesian"
                    self._state.O_T_EE = motion
                time.sleep(self.motion_reply_delay)

            def poll_motion(self):
                return not self.moving

        api = ModuleType("franky")
        api.Affine, api.Errors, api.Robot = Affine, Errors, Robot
        api.RealtimeConfig = SimpleNamespace(Enforce="enforce")
        api.ReferenceType = SimpleNamespace(Absolute=0)
        api.Frame = SimpleNamespace(EndEffector="ee")
        api.CartesianMotion = lambda target, reference, scale, return_when_finished: target
        api.CartesianStopMotion = lambda: None
        api.JointState = np.array
        api.JointMotion = lambda target, reference, scale, return_when_finished: ("joint", target)
        api.JointStopMotion = lambda: "joint stop"
        api.Duration = int
        api.Twist = lambda linear=(0, 0, 0), angular=(0, 0, 0): (tuple(linear), tuple(angular))
        api.CartesianVelocityWaypoint = lambda target, **kwargs: SimpleNamespace(target=target, **kwargs)
        api.CartesianVelocityWaypointMotion = lambda waypoints, relative_dynamics_factor: ("velocity", waypoints)
        api.CartesianVelocityStopMotion = lambda: "velocity stop"
        api.Gripper = lambda ip: Gripper()

        class FrankyService(rpyc.SlaveService):
            def on_connect(self, conn):
                pass

            def getmodule(self, name):
                if name != "franky":
                    raise AssertionError(f"Unexpected module {name}")
                return api

        server = ThreadedServer(FrankyService, hostname="127.0.0.1", port=0,
                                protocol_config={"allow_all_attrs": True})
        thread = threading.Thread(target=server.start, daemon=True)
        thread.start()
        self.addCleanup(thread.join, 1)
        self.addCleanup(server.close)
        self.addCleanup(sys.modules.pop, "franky", None)
        with patch.dict(os.environ, {"FRANKY_SERVER_PORT": str(server.port)}):
            robot = RemoteRobot("mock-only", True, time.monotonic() + 5)
        self.addCleanup(robot.close)
        self.assertFalse(robot.conn._config["allow_pickle"])
        sample = robot.sample()
        self.assertIs(type(sample.q), np.ndarray)
        self.assertTrue(sample.idle)
        self.assertAlmostEqual(robot.read_width(), 0.04)
        Gripper.read_delay = RPC_TIMEOUT + 0.05
        with self.assertLogs("jog_robot", "INFO") as logs:
            self.assertIsNone(robot.read_width())
        self.assertIn("RPC timed out", logs.output[0])
        self.assertTrue(robot.sample().idle)
        Gripper.read_delay = 0.0
        self.assertAlmostEqual(robot.read_width(), 0.04)
        jog = Jog(4, -1, 1, "Tool", 0.05)
        workspace = Workspace(np.array([0.35, 0.05, 0.25]), np.array([0.45, 0.15, 0.35]))
        slow_clock = robot.conn.root.eval(f"lambda: (time.sleep({RPC_TIMEOUT + 0.05}), time.monotonic())[1]")
        with patch.object(robot, "controller_clock", slow_clock), self.assertLogs("jog_robot", "INFO"):
            target, reason = robot.start(jog, workspace, deadline=time.monotonic() + 0.75)
        self.assertIsNone(target)
        self.assertIn("clock request timed out", reason)
        self.assertTrue(robot.finished())
        np.testing.assert_allclose(robot.sample().pose, sample.pose, atol=1e-12)

        Robot.next_xyz = (0.41, 0.1, 0.3)
        dispatch_pose = sample.pose.copy()
        dispatch_pose[:3, 3] = Robot.next_xyz
        target, reason = robot.start(jog, workspace)
        self.assertEqual(reason, "")
        np.testing.assert_allclose(target, jog.target(dispatch_pose), atol=1e-12)
        self.assertFalse(robot.finished())
        np.testing.assert_allclose(robot.sample().pose, target, atol=1e-12)
        robot.stop()
        self.assertTrue(robot.finished())
        target, reason = robot.start(Home(), workspace)
        self.assertEqual(reason, "")
        at_home = robot.sample()
        np.testing.assert_allclose(at_home.q, np.deg2rad([0, -45, 0, -135, 0, 90, 45]), atol=1e-12)
        np.testing.assert_allclose(target, at_home.pose, atol=1e-12)
        np.testing.assert_allclose(target[:3, 3], Robot.home_xyz, atol=1e-12)
        robot.stop()
        with patch.object(Robot, "home_xyz", (0.46, 0.1, 0.3)):
            target, reason = robot.start(Home(), workspace)
        self.assertIsNone(target)
        self.assertIn("target is outside", reason)
        self.assertTrue(robot.finished())

        drive = VelocityJog(0, 1, 1, "Base", 0.05)
        accepted, reason = robot.drive(drive, workspace, deadline=time.monotonic() + HOLD_TIMEOUT, cancelled=None)
        self.assertTrue(accepted, reason)
        moving, stopping = Robot.latest_waypoints
        self.assertEqual(moving.target, ((0.001, 0, 0), (0, 0, 0)))
        self.assertEqual(moving.max_total_duration, moving.hold_target_duration)
        self.assertGreater(moving.max_total_duration, 0)
        self.assertLessEqual(moving.max_total_duration, HOLD_TIMEOUT * 1000)
        self.assertEqual(stopping.target, ((0, 0, 0), (0, 0, 0)))
        self.assertFalse(robot.finished())
        robot.stop()
        self.assertTrue(robot.finished())

        Robot.next_xyz = (0.4499, 0.1, 0.3)
        accepted, reason = robot.drive(drive, workspace, deadline=time.monotonic() + HOLD_TIMEOUT, cancelled=None)
        self.assertIsNone(accepted)
        self.assertIn("workspace limit", reason)
        self.assertTrue(robot.finished())

        target, reason = robot.start(jog, workspace, deadline=time.monotonic() - 0.01)
        self.assertIsNone(target)
        self.assertIn("expired", reason)
        self.assertTrue(robot.finished())

        Robot.motion_reply_delay = RPC_TIMEOUT + 0.05
        with self.assertRaisesRegex(TimeoutError, "Jog dispatch timed out"):
            robot.start(Home(), workspace)
        self.assertFalse(robot.finished())
        Robot.motion_reply_delay = 0.0
        robot.stop()

        Robot.next_xyz = (0.4495, 0.1, 0.3)
        target, reason = robot.start(Jog(0, 1, 1, "Base", 0.05), workspace)
        self.assertIsNone(target)
        self.assertIn("target is outside", reason)
        self.assertTrue(robot.finished())

        Robot.advance_stamp = False
        sample = robot.sample()
        Robot.read_delay = STATE_MAX_AGE + 0.04
        target, reason = robot.start(jog, workspace)
        self.assertEqual(reason, "")
        self.assertFalse(robot.finished())
        np.testing.assert_allclose(target, jog.target(sample.pose), atol=1e-12)
        self.assertEqual(robot.sample().robot_ms, sample.robot_ms)
        robot.stop()
        self.assertTrue(robot.finished())
        robot.close()
        sys.modules.pop("franky")

        Robot.read_delay = 0.0
        with patch.dict(os.environ, {"FRANKY_SERVER_PORT": str(server.port)}):
            monitor = RemoteRobot("mock-only", True, time.monotonic() + 5, monitor_only=True)
        self.addCleanup(monitor.close)
        Robot.read_delay = RPC_TIMEOUT + 0.05
        self.assertTrue(monitor.sample().idle)
        self.assertEqual(monitor.conn._config["sync_request_timeout"], RPC_TIMEOUT)


if __name__ == "__main__":
    unittest.main()
