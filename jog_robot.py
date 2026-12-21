"""One workstation worker owns Franky Remote; the GUI exchanges local data only."""

from dataclasses import dataclass, replace
import inspect
import logging
import math
import os
import threading
import time

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from jog_pose import ARM_JOINTS, Fr3Model, Home, MAX_DYNAMICS, VelocityJog, compose_jog, finite_array, native_pose, rigid_transform


LOG = logging.getLogger(__name__)
STATE_MAX_AGE = 0.30
TELEMETRY_MAX_AGE = 2.0
RPC_TIMEOUT = 0.5
STARTUP_TIMEOUT = 20.0
IDLE_SPEED = 0.01  # rad/s, measured joint speed
HOLD_HZ = 10
HOLD_TIMEOUT = 0.25
WAITING_FOR_IDLE = "Waiting for the robot to become idle and stationary"

# These fixed helpers use the existing Franky Remote SlaveService. They run in the
# RPC service thread and return brine-native values, so no array proxy is unpickled.
ERROR_FIELDS = """lambda errors_class: tuple(
    name for name, attr in vars(errors_class).items() if isinstance(attr, property))"""
READ_STATE = """lambda robot, fields: (lambda s, errors: (
    s.time.to_msec(), str(s.robot_mode).rsplit('.', 1)[-1],
    any(getattr(errors, name) for name in fields), tuple(s.q.tolist()), tuple(s.dq.tolist()),
    tuple(map(tuple, s.O_T_EE.matrix.tolist())), tuple(map(tuple, s.F_T_EE.matrix.tolist())),
    tuple(s.O_F_ext_hat_K.tolist())))(state := robot.state, state.current_errors)"""
AFFINE_CHECK = """lambda f, xyz, xyzw: tuple(map(tuple, f.Affine(xyz, xyzw).matrix.tolist()))"""


def controller_state_ready(state, fields, idle_speed, continuing=False):
    finite_array(state.q, (7,))
    speed = np.max(np.abs(finite_array(state.dq, (7,))))
    mode = str(state.robot_mode).rsplit(".", 1)[-1]
    errors = state.current_errors
    if any(getattr(errors, name) for name in fields):
        return False
    return mode in ("Idle", "Move") if continuing else mode == "Idle" and speed <= idle_speed


def start_on_controller(api, robot, fields, target_values, frame, scale, bounds, idle_speed, expires):
    """Validate and start one motion in the RPC service thread."""
    if time.monotonic() >= expires:
        return None, "Jog expired before controller validation"
    state = robot.state
    if not controller_state_ready(state, fields, idle_speed):
        return None, "Robot must be idle, stationary and free of active errors"
    measured = rigid_transform(state.O_T_EE.matrix)
    lower, upper = np.asarray(bounds)
    if not np.all((lower <= measured[:3, 3]) & (measured[:3, 3] <= upper)):
        return None, "Measured EE is outside the configured workspace"
    if frame == "Joint":
        joints = finite_array(target_values, (7,))
        target = rigid_transform(robot.model.pose(api.Frame.EndEffector, joints, state.F_T_EE, state.EE_T_K).matrix)
    else:
        target = compose_jog(measured, target_values, frame == "Tool")
    if not np.all((lower <= target[:3, 3]) & (target[:3, 3] <= upper)):
        return None, "Requested EE target is outside the configured workspace"
    if frame == "Joint":
        motion = api.JointMotion(api.JointState(joints), api.ReferenceType.Absolute, scale, return_when_finished=True)
    else:
        motion = api.CartesianMotion(api.Affine(target), api.ReferenceType.Absolute, scale, return_when_finished=True)
    if time.monotonic() >= expires:
        return None, "Jog expired before motion dispatch"
    robot.move(motion, asynchronous=True)
    return tuple(map(tuple, target.tolist())), ""


def drive_on_controller(api, robot, fields, velocity, tool_frame, scale, continuing, lookahead,
                        bounds, idle_speed, expires):
    if time.monotonic() >= expires:
        return None, "Jog hold expired before controller validation"
    state = robot.state
    if not controller_state_ready(state, fields, idle_speed, continuing):
        return None, "Robot mode or active errors prevent velocity jogging"
    measured = rigid_transform(state.O_T_EE.matrix)
    linear, angular = finite_array(velocity, (6,)).reshape(2, 3)
    if tool_frame:
        linear, angular = measured[:3, :3] @ linear, measured[:3, :3] @ angular
    lower, upper = np.asarray(bounds)
    xyz = measured[:3, 3]
    projected = xyz + lookahead * linear
    if not np.all((lower <= xyz) & (xyz <= upper) & (lower <= projected) & (projected <= upper)):
        return None, "Jog reached the configured workspace limit"
    remaining_ms = int((expires - time.monotonic()) * 1000)
    if remaining_ms <= 0:
        return None, "Jog hold expired before motion dispatch"
    duration = api.Duration(remaining_ms)
    # Limit the whole moving waypoint, including acceleration, and end at zero twist.
    motion = api.CartesianVelocityWaypointMotion([
        api.CartesianVelocityWaypoint(api.Twist(linear, angular), hold_target_duration=duration,
                                      max_total_duration=duration),
        api.CartesianVelocityWaypoint(api.Twist()),
    ], relative_dynamics_factor=scale)
    if time.monotonic() >= expires:
        return None, "Jog hold expired before motion dispatch"
    robot.move(motion, asynchronous=True)
    return True, ""


@dataclass(frozen=True)
class Sample:
    observed: float
    robot_ms: int
    mode: str
    errors: bool
    q: np.ndarray
    dq: np.ndarray
    pose: np.ndarray
    flange_to_ee: np.ndarray
    wrench: np.ndarray

    @classmethod
    def from_values(cls, observed, values):
        stamp, mode, errors, q, dq, pose, offset, wrench = values
        if type(stamp) is not int or stamp < 0:
            raise ValueError("Invalid robot timestamp")
        return cls(observed, stamp, mode, errors, finite_array(q, (7,)), finite_array(dq, (7,)),
                   rigid_transform(pose), rigid_transform(offset), finite_array(wrench, (6,)))

    @property
    def idle(self):
        return self.mode == "Idle" and not self.errors and np.max(np.abs(self.dq)) <= IDLE_SPEED


class RemoteRobot:
    def __init__(self, address, hand, deadline, *, monitor_only=False, idle_timeout=2.0):
        # Import eagerly connects in franky-client 0.1.0. Leave that call on this
        # worker, and use a deadline before constructing a Robot if import stalls.
        os.environ["FRANKY_SERVER_IP"] = "127.0.0.1"
        os.environ.setdefault("FRANKY_SERVER_PORT", "18861")
        import franky

        self.conn = franky._conn  # The existing proxy's only connection in this process.
        try:
            self.conn._config["sync_request_timeout"] = max(0.01, deadline - time.monotonic())
            self.api = self.conn.root.getmodule("franky")
            self.read_state = self.conn.root.eval(READ_STATE)
            self.error_fields = self.conn.root.eval(ERROR_FIELDS)(self.api.Errors)
            if not self.error_fields:
                raise RuntimeError("Franky did not expose its robot error flags")
            # Use the same NumPy pose math on the controller and in mock mode.
            # Only these fixed functions are evaluated in the service's connection namespace.
            if not monitor_only:
                helpers = (finite_array, rigid_transform, compose_jog, controller_state_ready,
                           start_on_controller, drive_on_controller)
                self.conn.root.execute("import time\nimport numpy as np\n\n" + "\n\n".join(map(inspect.getsource, helpers)))
                self.start_move = self.conn.root.eval("start_on_controller")
                self.drive_move = self.conn.root.eval("drive_on_controller")
            check_affine = self.conn.root.eval(AFFINE_CHECK)
            test = np.eye(4)
            test[:3, :3] = Rotation.from_euler("z", 90, degrees=True).as_matrix()
            test[:3, 3] = (0.1, 0.2, 0.3)
            if not np.allclose(check_affine(self.api, *native_pose(test)), test, rtol=0, atol=1e-9):
                raise RuntimeError("Franky Affine did not match the expected xyzw quaternion convention")
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("Franky Remote startup exceeded its deadline")
            self.conn._config["sync_request_timeout"] = remaining
            # Franky applies its collision defaults when constructing the Robot.
            self.robot = self.api.Robot(address, relative_dynamics_factor=MAX_DYNAMICS,
                                        realtime_config=self.api.RealtimeConfig.Enforce)
            self.conn._config["sync_request_timeout"] = RPC_TIMEOUT
            self.state_timeout = idle_timeout
            self.controller_clock = self.conn.root.eval("time.monotonic" if not monitor_only else "__import__('time').monotonic")
            self.poll_motion = self.robot.poll_motion
            self.address, self.hand, self.gripper = address, hand, None
            self._stop_motion_name = "CartesianStopMotion"
        except Exception:
            self.close()
            raise

    def sample(self, timeout=None):
        observed = time.monotonic()
        timeout = self.state_timeout if timeout is None else timeout
        config = self.conn._config
        previous_timeout = config["sync_request_timeout"]
        config["sync_request_timeout"] = timeout
        try:
            values = self.read_state(self.robot, self.error_fields)
        except TimeoutError as exc:
            raise TimeoutError(f"Robot state read timed out after {timeout:g} s") from exc
        finally:
            config["sync_request_timeout"] = previous_timeout
        return Sample.from_values(observed, values)

    def read_width(self):
        if not self.hand:
            return None
        try:
            if self.gripper is None:
                self.gripper = self.api.Gripper(self.address)
            width = float(self.gripper.width)
        except TimeoutError:
            LOG.info("Gripper width unavailable: RPC timed out")
            return None
        except (OSError, EOFError):
            raise
        except Exception as exc:
            # A gripper-side device/API error leaves the arm state available.
            LOG.info("Gripper width unavailable: %s", str(exc).splitlines()[0])
            return None
        return width if math.isfinite(width) and 0 <= width <= 0.08 else None

    def sample_active(self):
        return self.sample(RPC_TIMEOUT)

    def start(self, jog, workspace, *, deadline=None, cancelled=None):
        if isinstance(jog, Home):
            target_values, frame = jog.joints, "Joint"
            stop_motion_name = "JointStopMotion"
        else:
            target_values, frame = tuple(map(tuple, jog.increment().tolist())), jog.frame
            stop_motion_name = "CartesianStopMotion"
        # Franky multiplies motion scaling by the robot-wide limit.
        values = (target_values, frame, jog.dynamics / MAX_DYNAMICS)
        target, reason = self._dispatch(self.start_move, values, stop_motion_name, workspace, deadline, cancelled)
        return (rigid_transform(target) if target is not None else None), reason

    def drive(self, jog, workspace, *, deadline, cancelled, continuing=False):
        values = (jog.velocity(), jog.frame == "Tool", jog.dynamics / MAX_DYNAMICS, continuing, 2 * HOLD_TIMEOUT)
        return self._dispatch(self.drive_move, values, "CartesianVelocityStopMotion", workspace, deadline, cancelled)

    def _dispatch(self, start, values, stop_motion_name, workspace, deadline, cancelled):
        if workspace is None:
            raise ValueError("Physical jogging requires a validated workspace")
        bounds = (tuple(workspace.lower.tolist()), tuple(workspace.upper.tolist()))
        if deadline is None:
            deadline = time.monotonic() + RPC_TIMEOUT
        if time.monotonic() >= deadline:
            return None, "Jog expired before dispatch"
        try:
            controller_now = self.controller_clock()
        except TimeoutError:
            reason = "Jog skipped because the controller clock request timed out"
            LOG.info(reason)
            return None, reason
        if cancelled is not None and cancelled():
            return None, "Jog cancelled before dispatch"
        # The remote clock was sampled before this reply arrived. This mapping
        # shortens the lease by the return delay, without synchronised clocks.
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return None, "Jog expired before dispatch"
        # Record the control mode before dispatch so a lost reply can still be stopped.
        self._stop_motion_name = stop_motion_name
        try:
            return start(self.api, self.robot, self.error_fields, *values, bounds, IDLE_SPEED, controller_now + remaining)
        except TimeoutError as exc:
            raise TimeoutError("Jog dispatch timed out. The controller may have started motion.") from exc

    def finished(self):
        # The C++ implementation returns true once joined, rethrowing a control error.
        return bool(self.poll_motion())

    def stop(self):
        if not self.finished():
            self.robot.move(getattr(self.api, self._stop_motion_name)(), asynchronous=True)

    def abort(self):
        # Use Franky's preemptive stop if the regular controlled stop cannot be confirmed.
        self.robot.stop()

    def close(self):
        self.conn.close()


class MockRobot:
    def __init__(self, hand):
        self.model = Fr3Model(hand)
        self.q = np.array([0, -0.45, 0, -2.1, 0, 1.65, np.pi / 4])
        self.start_q = self.end_q = self.q
        self.started = self.duration = 0.0
        self._velocity_mode = False
        self.joint_limits = np.array([
            [self.model.urdf.joint_map[name].limit.lower, self.model.urdf.joint_map[name].limit.upper]
            for name in ARM_JOINTS
        ]).T

    def sample(self):
        now = time.monotonic()
        moving = not self.finished()
        u = np.clip((now - self.started) / self.duration, 0, 1) if self.duration else 1.0
        delta = self.end_q - self.start_q
        if self._velocity_mode:
            self.q = self.start_q + u * delta
            dq = delta / self.duration if moving else np.zeros(7)
        else:
            self.q = self.start_q + (u**2 * (3 - 2 * u)) * delta
            dq = (6 * u * (1 - u) / self.duration) * delta if moving else np.zeros(7)
        return Sample(now, int(now * 1000), "Move" if moving else "Idle", False,
                      self.q, dq, self.model.fk(self.q), self.model.nominal_offset, np.zeros(6))

    def read_width(self):
        return 0.04 if self.model.hand else None

    def sample_active(self):
        return self.sample()

    def start(self, jog, workspace, *, deadline=None, cancelled=None):
        sample = self.sample()
        if not sample.idle:
            return None, "Robot must be idle, stationary and free of active errors"
        if workspace is not None and not workspace.contains(sample.pose):
            return None, "Measured EE is outside the configured workspace"
        if isinstance(jog, Home):
            end_q = finite_array(jog.joints, (7,))
            target = self.model.fk(end_q)
        else:
            end_q = None
            target = jog.target(sample.pose)
        if workspace is not None and not workspace.contains(target):
            return None, "Requested EE target is outside the configured workspace"

        if end_q is None:
            end_q = self._solve_ik(target)
        if deadline is not None and time.monotonic() >= deadline:
            return None, "Jog expired before motion dispatch"
        if cancelled is not None and cancelled():
            return None, "Jog cancelled before dispatch"
        self.start_q, self.end_q = self.q, end_q
        self.started = time.monotonic()
        self.duration = 0.45 * MAX_DYNAMICS / jog.dynamics
        self._velocity_mode = False
        return target, ""

    def drive(self, jog, workspace, *, deadline, cancelled, continuing=False):
        sample = self.sample()
        if not continuing and not sample.idle:
            return None, "Robot mode or active errors prevent velocity jogging"
        if workspace is not None and (not workspace.contains(sample.pose)
                                      or not workspace.contains(jog.target(sample.pose, 2 * HOLD_TIMEOUT))):
            return None, "Jog reached the configured workspace limit"
        duration = deadline - time.monotonic()
        if duration <= 0:
            return None, "Jog hold expired before motion dispatch"
        end_q = self._solve_ik(jog.target(sample.pose, duration))
        started = time.monotonic()
        if deadline <= started or (cancelled is not None and cancelled()):
            return None, "Jog hold ended before motion dispatch"
        # Keep the simulation moving at the requested rate until this lease ends.
        current = self.sample().q if continuing else sample.q
        self.start_q, self.end_q = current, current + (end_q - sample.q) * (deadline - started) / duration
        self.started, self.duration = started, deadline - started
        self._velocity_mode = True
        return True, ""

    def _solve_ik(self, target):
        def residual(q):
            current = self.model.fk(q)
            rotation = Rotation.from_matrix(target[:3, :3].T @ current[:3, :3]).as_rotvec()
            return np.r_[current[:3, 3] - target[:3, 3], rotation, 1e-3 * (q - self.q)]

        result = least_squares(residual, self.q, bounds=self.joint_limits, max_nfev=25)
        if np.linalg.norm(result.fun[:6]) > 1e-4:
            raise ValueError("Mock IK could not reach the requested pose")
        return result.x

    def finished(self):
        return time.monotonic() >= self.started + self.duration

    def stop(self):
        self.sample()
        self.start_q = self.end_q = self.q
        self.duration = 0

    abort = stop

    def close(self):
        pass


@dataclass(frozen=True)
class View:
    sample: Sample | None = None
    target: np.ndarray | None = None
    owner: int | None = None
    held: tuple[int, int] | None = None
    status: str = "disabled"
    connection: str = "Connecting"
    last_request: str = "—"
    message: str = ""
    width: float | None = None
    state_read_ms: float | None = None


class RobotWorker:
    def __init__(self, factory, workspace, rate, hand, *, require_workspace=False,
                 display_delay=STATE_MAX_AGE, active_age=STATE_MAX_AGE, jog_expiry=0.75):
        self.factory, self.workspace, self.period, self.hand = factory, workspace, 1 / rate, hand
        self.jog_available = workspace is not None or not require_workspace
        # Physical jogging validates the controller's state in the motion RPC.
        self._check_state_freshness = not (require_workspace and self.jog_available)
        self.display_delay, self.active_age, self.jog_expiry = display_delay, active_age, jog_expiry
        self._jog_deadline = self._motion_started = 0.0
        self._lock = threading.Condition()
        self._view = View()
        self._clients = set()
        self._pending = None  # A reservation is taken at click time; there is no jog queue.
        self._held_jog = None
        self._hold_deadline = self._sent_hold_deadline = 0.0
        self._active = self._stop = self._stopping = self._shutdown = False
        self._deadline = time.monotonic() + STARTUP_TIMEOUT
        self._thread = threading.Thread(target=self._run, name="robot-worker", daemon=True)
        self._thread.start()

    def _update(self, **updates):
        self._view = replace(self._view, **updates)

    def view(self):
        with self._lock:
            view = self._view
            now = time.monotonic()
            if view.connection == "Connecting" and now > self._deadline:
                return replace(view, connection="Startup stalled", status="error",
                               message="Franky client did not finish connecting. Restart the application.")
            if view.sample is not None:
                age = now - view.sample.observed
                if self._check_state_freshness:
                    if self._active and now - max(view.sample.observed, self._motion_started) > self.active_age:
                        return replace(view, connection="State stale", status="error", sample=None,
                                       message="Robot state expired. Use the physical stop if needed.")
                    if age > TELEMETRY_MAX_AGE:
                        return replace(view, connection="Waiting for state", status="disabled", sample=None)
                if age > self.display_delay:
                    return replace(view, connection="Delayed telemetry")
            return view

    def connected(self, client_id):
        with self._lock:
            self._clients.add(client_id)

    def disconnected(self, client_id):
        with self._lock:
            self._clients.discard(client_id)
            if self._view.owner == client_id:
                self._request_stop("Operator browser disconnected")

    def _disarm_reason(self, sample):
        if sample is None:
            return "Robot state is unavailable"
        if sample.errors:
            return "Robot reports active errors"
        if sample.mode not in ("Idle", "Move"):
            return f"Robot mode {sample.mode} prevents jogging"
        if self.workspace is not None and not self.workspace.contains(sample.pose):
            return "Measured EE is outside the configured workspace"
        return ""

    def _update_armed_readiness(self, sample):
        reason = self._disarm_reason(sample)
        if reason or not sample.idle:
            self._pending = None
            if reason:
                self._update(owner=None, status="disabled", message=reason)
            else:
                self._update(status="waiting", message=WAITING_FOR_IDLE)
            return False
        if self._view.status == "waiting":
            self._update(status="idle", message="")
        return True

    def enable(self, client_id):
        with self._lock:
            if (not self.jog_available or client_id not in self._clients or self._view.owner is not None or self._active
                    or self._stop or self._shutdown or self._view.connection != "Connected"):
                return
            sample = self._view.sample
            reason = self._disarm_reason(sample)
            if reason or not sample.idle:
                self._update(message=reason or WAITING_FOR_IDLE)
            else:
                self._update(owner=client_id, status="idle", message="")

    def submit_home(self, client_id, translation_mm_s=0.1, rotation_deg_s=0.1):
        self.submit(client_id, Home(translation_mm_s, rotation_deg_s))

    def hold(self, client_id, jog):
        with self._lock:
            if self._view.owner != client_id:
                return
            if self._held_jog is None:
                if not self._active and self._pending is None:
                    self.submit(client_id, jog)
            elif self._held_jog == jog and time.monotonic() < self._hold_deadline:
                self._hold_deadline = time.monotonic() + HOLD_TIMEOUT
                self._lock.notify()

    def release(self, client_id, axis, sign):
        with self._lock:
            if self._view.owner == client_id and self._view.held == (axis, sign):
                self._clear_hold()
                self._pending = None
                self._stop = self._active and not self._stopping
                self._update(status="moving" if self._active else "idle", message="")
                self._lock.notify()

    def _clear_hold(self):
        self._held_jog = None
        self._update(held=None)

    def submit(self, client_id, jog):
        with self._lock:
            if not self.jog_available:
                return
            if self._view.owner != client_id or client_id not in self._clients or self._shutdown:
                if self._view.owner is None and self._view.status in ("disabled", "stopped"):
                    self._update(message="Enable jogging before requesting a move")
                return
            if self._pending or self._active or self._stop or self._held_jog is not None:
                self._update(message="Jog rejected while another request is active")
                return
            try:
                jog.validate()
            except ValueError as exc:
                self._update(message=str(exc))
                return
            self._update(last_request=jog.describe())
            if not self._update_armed_readiness(self._view.sample):
                return
            self._pending = jog
            self._jog_deadline = time.monotonic() + self.jog_expiry
            if isinstance(jog, VelocityJog):
                self._held_jog = jog
                self._hold_deadline = time.monotonic() + HOLD_TIMEOUT
                self._sent_hold_deadline = 0.0
                self._update(held=(jog.axis, jog.sign), target=None)
            self._update(status="moving", message="Checking current robot state")
            self._lock.notify()

    def stop(self, client_id):
        with self._lock:
            if self.jog_available and client_id in self._clients:
                self._request_stop("Software stop requested")

    def _request_stop(self, message):
        self._pending = None
        self._clear_hold()
        self._stop = self._active and not self._stopping
        if self._view.status != "error":
            self._update(owner=None, status="moving" if self._active else "stopped", message=message)
        self._lock.notify()

    def close(self):
        with self._lock:
            self._shutdown = True
            self._request_stop("Application closing")
        self._thread.join(timeout=3.0)
        if self._thread.is_alive():
            LOG.error("Worker shutdown or stop was not confirmed")

    def _refresh(self, robot):
        sample = robot.sample_active() if self._active else robot.sample()
        now = time.monotonic()
        with self._lock:
            read_time = now - sample.observed
            self._update(state_read_ms=read_time * 1000)
            if self._check_state_freshness:
                previous = self._view.sample
                if previous is not None and sample.robot_ms < previous.robot_ms:
                    raise RuntimeError("Robot timestamp went backwards")
                repeated = previous is not None and sample.robot_ms == previous.robot_ms
                if read_time > TELEMETRY_MAX_AGE or (self._active and read_time > self.active_age):
                    raise RuntimeError(f"Robot state read took {read_time * 1000:.0f} ms")
                if repeated and now - previous.observed > TELEMETRY_MAX_AGE:
                    raise RuntimeError("Robot timestamp stopped advancing")
                if (self._active and previous is not None
                        and now - max(previous.observed, self._motion_started) > self.active_age):
                    reason = "Robot timestamp stopped advancing" if repeated else "Robot state expired between updates"
                    raise RuntimeError(reason)
                if repeated:
                    return None
            self._update(sample=sample, connection="Connected")
            if self._active:
                if sample.errors or sample.mode not in ("Idle", "Move"):
                    raise RuntimeError(f"Unexpected robot mode or error during motion ({sample.mode})")
                if self.workspace is not None and not self.workspace.contains(sample.pose):
                    self._request_stop("Measured EE left the configured workspace")
            elif self._view.owner is not None:
                self._update_armed_readiness(sample)
        return sample

    def _start(self, robot, jog, sample):
        with self._lock:
            if jog is not self._pending or self._shutdown:
                return
            self._pending = None
            velocity = isinstance(jog, VelocityJog)
            deadline = self._hold_deadline if velocity else self._jog_deadline
            if time.monotonic() >= deadline:
                if velocity:
                    self._request_stop("Jog hold signal timed out")
                else:
                    self._update(status="idle", message="Jog expired before dispatch")
                return
            if not self._update_armed_readiness(sample):
                if velocity:
                    self._clear_hold()
                return
            # The backends validate Home and velocity jogs using the controller state.
            if (not isinstance(jog, (Home, VelocityJog)) and self.workspace is not None
                    and not self.workspace.contains(jog.target(sample.pose))):
                self._update(status="idle", message="Requested EE target is outside the configured workspace")
                return
            # Commit this one RPC. A stop/disconnect after this point preempts it
            # on the next worker iteration without creating a second control owner.
            self._active = True
            if velocity:
                self._sent_hold_deadline = deadline
            self._motion_started = time.monotonic()
            self._update(status="moving", message="Checking controller state")

        start = robot.drive if velocity else robot.start
        target, reason = start(jog, self.workspace, deadline=deadline, cancelled=self._cancelled)
        with self._lock:
            if target is not None:
                self._motion_started = time.monotonic()
                if not velocity:
                    self._update(target=target)
                if not self._stop:
                    self._update(message="")
            else:
                self._active = False
                if velocity and self._held_jog is jog:
                    self._request_stop(reason)
                    return
                stopped = (self._stop or self._stopping) and self._view.owner is None
                self._stop = self._stopping = False
                self._update(status="stopped" if stopped else "idle", message=reason)

    def _cancelled(self):
        with self._lock:
            return self._stop or self._shutdown or self._view.owner is None

    def _renew_hold(self, robot, jog):
        with self._lock:
            if self._held_jog is not jog or not self._active:
                return
            deadline = self._sent_hold_deadline = self._hold_deadline
        accepted, reason = robot.drive(jog, self.workspace, deadline=deadline, cancelled=self._cancelled, continuing=True)
        if accepted is None:
            with self._lock:
                if self._held_jog is jog:
                    self._request_stop(reason)

    def _run(self):
        robot = None
        try:
            robot = self.factory(self._deadline)
            next_read = next_width = 0.0
            while True:
                with self._lock:
                    if self._shutdown and not self._active:
                        break
                    now = time.monotonic()
                    if self._held_jog is not None and now >= self._hold_deadline:
                        self._request_stop("Jog hold signal timed out")
                    renewal = self._held_jog if self._active and self._hold_deadline > self._sent_hold_deadline else None
                    if not self._stop and self._pending is None and renewal is None and now < next_read:
                        wake = min(next_read, self._hold_deadline) if self._held_jog is not None else next_read
                        self._lock.wait(timeout=wake - now)
                        continue
                    stop, jog = self._stop, self._pending
                    if stop:
                        self._stop, self._stopping = False, True

                if stop:
                    robot.stop()
                if self._active and robot.finished():
                    with self._lock:
                        self._active = False
                        if self._held_jog is not None:
                            self._request_stop("Jog velocity command expired")
                        stopped = (self._stopping or self._stop) and self._view.owner is None
                        self._stopping = self._stop = False
                        if self._view.owner is not None or stopped:
                            self._update(status="stopped" if stopped else "idle")

                if jog is not None:
                    self._start(robot, jog, self._view.sample)
                    continue
                if renewal is not None:
                    self._renew_hold(robot, renewal)
                next_read = time.monotonic() + self.period
                self._refresh(robot)
                with self._lock:
                    # An optional gripper RPC should never take priority over a stop or a jog.
                    read_width = self.hand and time.monotonic() >= next_width and not (
                        self._active or self._stop or self._pending or self._shutdown)
                if read_width:
                    width = robot.read_width()
                    with self._lock:
                        self._update(width=width)
                    next_width = time.monotonic() + (0.2 if width is not None else 2.0)
        except Exception as exc:
            LOG.exception("Robot worker stopped")
            with self._lock:
                self._pending = None
                self._clear_hold()
                self._update(owner=None, status="error", connection="Fault · restart required", sample=None,
                             message=f"{type(exc).__name__}: {str(exc).splitlines()[0] if str(exc) else 'no details'}")
            if robot is not None and self._active:
                try:
                    robot.stop()
                    until = time.monotonic() + 1.0
                    while not robot.finished() and time.monotonic() < until:
                        time.sleep(0.02)
                    if not robot.finished():
                        raise RuntimeError("Controlled stop did not finish")
                except Exception:
                    LOG.exception("Controlled stop was not confirmed; attempting Franky's preemptive stop")
                    try:
                        robot.abort()
                    except Exception:
                        LOG.exception("Franky stop was not confirmed")
                        with self._lock:
                            self._update(message=self._view.message + " · Stop unconfirmed; use physical stop if needed")
        finally:
            if robot is not None:
                try:
                    robot.close()
                except Exception:
                    LOG.exception("Could not close robot connection")
