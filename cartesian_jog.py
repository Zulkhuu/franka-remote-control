#!/usr/bin/env python3
"""Viser Cartesian jog panel for an FR3 over the existing Franky Remote tunnel."""

import argparse
from itertools import product
import json
import logging
from pathlib import Path
import signal
import tempfile
import threading
import time
import warnings

import numpy as np
from scipy.spatial.transform import Rotation
import viser
from viser.extras import ViserUrdf

from jog_pose import (
    AXES, MAX_DYNAMICS, MAX_ROTATION_DEG_S, MAX_TRANSLATION_MM_S, MIN_DYNAMICS,
    Fr3Model, VelocityJog, Workspace, pose_error, viser_pose,
)
from jog_robot import HOLD_HZ, MockRobot, RemoteRobot, RobotWorker


DEFAULT_WORKSPACE = Path(__file__).resolve().with_name("workspace.toml")
SAVED_WORKSPACE = DEFAULT_WORKSPACE.with_name(".jog-workspace.json")


def load_saved_workspace(robot_ip, no_hand):
    data = json.loads(SAVED_WORKSPACE.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or set(data) != {"robot_ip", "no_hand", "min_m", "max_m"}:
        raise ValueError("Saved workspace is invalid. Save the checked bounds again.")
    if data["robot_ip"] != robot_ip or data["no_hand"] is not no_hand:
        raise ValueError("Saved workspace was recorded for a different robot address or Hand setting")
    return Workspace.from_bounds(data["min_m"], data["max_m"])


def save_workspace(workspace, robot_ip, no_hand):
    data = {"robot_ip": robot_ip, "no_hand": no_hand,
            "min_m": workspace.lower.tolist(), "max_m": workspace.upper.tolist()}
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=SAVED_WORKSPACE.parent,
                                         prefix=".jog-workspace-", delete=False) as file:
            temporary = Path(file.name)
            json.dump(data, file, allow_nan=False, indent=2)
            file.write("\n")
        temporary.replace(SAVED_WORKSPACE)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def text(handle, value):
    if handle.value != value:
        handle.value = value


def values(array, digits=2):
    return ",  ".join(f"{value:.{digits}f}" for value in array)


def build_panel(client, worker, physical, hand):
    gui = client.gui
    gui.set_panel_label("FR3 Cartesian jog")
    if not worker.jog_available:
        gui.add_markdown("**Physical FR3 · Monitor only**\n\nSupply validated workspace bounds at startup to enable jogging.")
    elif physical:
        gui.add_markdown("**Physical FR3** · Keep the physical stop within reach.")
    else:
        gui.add_markdown("**Mock FR3** · Simulated joints and wrench")
    connection = gui.add_text("Connection", "Connecting", disabled=True)
    age = gui.add_text("Telemetry age (ms)", "—", disabled=True)
    latency = gui.add_text("State read (ms)", "—", disabled=True, visible=physical,
                           hint="Most recent arm state request and response time, measured by this client")
    mode = gui.add_text("Robot mode", "—", disabled=True)
    motion = gui.add_text("Motion", "disabled", disabled=True)
    enable = gui.add_button("Enable Jogging", color="teal", disabled=True, visible=worker.jog_available)
    home = gui.add_button("Home", disabled=True, visible=worker.jog_available,
                          hint="Home scales joint dynamics from 0.01 to 0.05 using the lower slider percentage. "
                               "Cartesian speeds are not enforced during Home.")
    stop = gui.add_button("Stop Motion", color="red", visible=worker.jog_available,
                          hint="Software stop. Use the physical stop in an emergency.")

    jog_buttons = {}
    with gui.add_folder("Cartesian controls", visible=worker.jog_available):
        frame = gui.add_dropdown("Reference frame", ("Base", "Tool"), initial_value="Base")
        translation = gui.add_slider("Translation speed (mm/s)", min=0.1, max=MAX_TRANSLATION_MM_S, step=0.1, initial_value=1.0)
        rotation = gui.add_slider("Rotation speed (°/s)", min=0.1, max=MAX_ROTATION_DEG_S, step=0.1, initial_value=1.0)
        dynamics = gui.add_slider("Relative dynamics", min=MIN_DYNAMICS, max=MAX_DYNAMICS, step=0.005,
                                  initial_value=0.05)
        for axis, name in enumerate(AXES):
            for sign, symbol in ((-1, "−"), (1, "+")):
                button = gui.add_button(f"{name} {symbol}", disabled=True, hint="Hold to jog")
                jog_buttons[axis, sign] = button

                @button.on_hold(callback_hz=HOLD_HZ)
                async def hold_jog(_event, axis=axis, sign=sign):
                    speed = translation.value if axis < 3 else rotation.value
                    worker.hold(client.client_id, VelocityJog(axis, sign, speed, frame.value, dynamics.value))

                @button.on_click
                async def release_jog(_event, axis=axis, sign=sign):
                    worker.release(client.client_id, axis, sign)

    with gui.add_folder("Requested motion" if worker.jog_available else "Connection details"):
        request = gui.add_text("Last request", "—", disabled=True, visible=worker.jog_available)
        message = gui.add_text("Status detail", "—", disabled=True)
    with gui.add_folder("Robot state"):
        gui.add_markdown("Short axes with a white origin show the measured EE. Longer axes with a gold origin show the target."
                         if worker.jog_available else "Axes with a white origin show the measured EE.")
        xyz = gui.add_text("X, Y, Z (mm)", "—", disabled=True)
        rpy = gui.add_text("Roll, pitch, yaw (°)", "—", disabled=True)
        joints1 = gui.add_text("J1–J4 (°)", "—", disabled=True)
        joints2 = gui.add_text("J5–J7 (°)", "—", disabled=True)
        force = gui.add_text("Fx, Fy, Fz (N)", "—", disabled=True)
        torque = gui.add_text("Tx, Ty, Tz (N·m)", "—", disabled=True)
        gripper = gui.add_text("Hand width", "—", disabled=True)
        fk_error = gui.add_text("URDF FK error (mm / °)", "—", disabled=True,
                                hint="URDF flange FK plus the controller's configured flange-to-EE transform")
        tcp_difference = gui.add_text("Nominal TCP delta (mm / °)", "—", disabled=True,
                                      hint="Controller EE compared with URDF Hand TCP or bare flange")

    @enable.on_click
    async def activate(_event):
        worker.enable(client.client_id)

    @home.on_click
    async def go_home(_event):
        worker.submit_home(client.client_id, translation.value, rotation.value)

    @stop.on_click
    async def halt(_event):
        worker.stop(client.client_id)

    def render(view, measurement, fk_delta, tcp_delta):
        sample = view.sample
        ours = view.owner == client.client_id
        text(connection, view.connection)
        text(age, "—" if sample is None else f"{(time.monotonic() - sample.observed) * 1000:.0f}")
        text(latency, "—" if view.state_read_ms is None else f"{view.state_read_ms:.0f}")
        text(mode, sample.mode if sample is not None else "—")
        text(motion, view.status + (" · another tab has control" if view.owner is not None and not ours else ""))
        text(request, view.last_request)
        text(message, view.message or "—")
        enable.disabled = (not worker.jog_available or view.connection not in ("Connected", "Delayed telemetry") or sample is None
                           or not sample.idle or view.owner is not None or view.status == "moving")
        can_jog = ours and view.status == "idle" and sample is not None and sample.idle
        home.disabled = not can_jog
        for key, button in jog_buttons.items():
            button.disabled = not (can_jog or (ours and view.held == key))
        for field in (frame, translation, rotation, dynamics):
            field.disabled = view.status == "moving"
        for handle, value in zip((xyz, rpy, joints1, joints2, force, torque), measurement, strict=True):
            text(handle, value)
        if not hand:
            width = "Arm-only model"
        elif sample is None:
            width = "—"
        elif view.width is None:
            width = "Unavailable · displayed open"
        else:
            width = f"{view.width * 1000:.1f} mm ({'last measured' if physical else 'mock'})"
        text(gripper, width)
        text(fk_error, fk_delta)
        text(tcp_difference, tcp_delta)

    return render


def add_workspace(scene, workspace):
    vertices = np.array(list(product(*zip(workspace.lower, workspace.upper))))
    edges = [(a, b) for a in range(8) for b in range(a + 1, 8) if (a ^ b) in (1, 2, 4)]
    scene.add_line_segments("/configured-workspace", vertices[np.array(edges)], (116, 166, 197),
                            thickness=1.5, thickness_units="screen")


class RobotScene:
    def __init__(self, server, model, workspace):
        self.server, self.model = server, model
        scene = server.scene
        scene.set_up_direction("+z")
        scene.add_grid("/ground", width=2.0, height=2.0, cell_size=0.10, section_size=0.5,
                       position=(0, 0, -0.003), fade_distance=3.0)
        scene.add_frame("/robot", axes_length=0.16, axes_radius=0.003, origin_color=(120, 153, 204))
        self.urdf = ViserUrdf(server, model.urdf, root_node_name="/robot")
        self.urdf.show_visual = False
        self.actual = scene.add_frame("/measured-ee", axes_length=0.085, axes_radius=0.003,
                                      origin_radius=0.006, origin_color=(245, 245, 245), visible=False)
        self.target = scene.add_frame("/target-ee", axes_length=0.13, axes_radius=0.0017,
                                      origin_radius=0.0035, origin_color=(255, 185, 40), visible=False)
        if workspace is not None:
            add_workspace(scene, workspace)
        self.last_sample = self.last_target = self.last_width = None
        self.measurement = ("—",) * 6
        self.fk_delta = self.tcp_delta = "—"

    def render(self, view):
        sample = view.sample
        if sample is self.last_sample and view.target is self.last_target and view.width == self.last_width:
            return
        with self.server.atomic():
            self.actual.visible = self.urdf.show_visual = sample is not None
            if sample is not None:
                self.urdf.update_cfg(self.model.configuration(sample.q, view.width))
                self.actual.position, self.actual.wxyz = viser_pose(sample.pose)
                flange = self.model.flange_pose()
                configured = flange @ sample.flange_to_ee
                nominal = flange @ self.model.nominal_offset
                fk_m, fk_rad = pose_error(sample.pose, configured)
                tcp_m, tcp_rad = pose_error(configured, nominal)
                self.fk_delta = f"{fk_m * 1000:.2f} / {np.rad2deg(fk_rad):.2f}"
                self.tcp_delta = f"{tcp_m * 1000:.2f} / {np.rad2deg(tcp_rad):.2f}"
                with warnings.catch_warnings():
                    warnings.filterwarnings("ignore", message="Gimbal lock detected.*")
                    rpy = Rotation.from_matrix(sample.pose[:3, :3]).as_euler("xyz", degrees=True)
                q_deg = np.rad2deg(sample.q)
                self.measurement = (values(sample.pose[:3, 3] * 1000), values(rpy), values(q_deg[:4]),
                                    values(q_deg[4:]), values(sample.wrench[:3]), values(sample.wrench[3:]))
            else:
                self.measurement = ("—",) * 6
                self.fk_delta = self.tcp_delta = "—"
            if view.target is not self.last_target:
                self.target.visible = view.target is not None
                if view.target is not None:
                    self.target.position, self.target.wxyz = viser_pose(view.target)
        self.last_sample, self.last_target, self.last_width = sample, view.target, view.width


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--mock", action="store_true", help="Use simulated FR3 data")
    modes.add_argument("--physical", action="store_true", help="Connect to the real robot through Franky Remote (default)")
    modes.add_argument("--save-workspace", action="store_true", help="Save validated bounds and exit without connecting")
    parser.add_argument("--monitor-only", action="store_true", help="Monitor the physical robot with motion controls disabled")
    parser.add_argument("--workspace", type=Path,
                        help="Override the physical mode default of workspace.toml next to the script")
    parser.add_argument("--saved-workspace", action="store_true", help="Use the workspace recorded with --save-workspace")
    parser.add_argument("--workspace-min-m", nargs=3, type=float, metavar=("X", "Y", "Z"),
                        help="Validated base-frame XYZ lower bounds in metres")
    parser.add_argument("--workspace-max-m", nargs=3, type=float, metavar=("X", "Y", "Z"),
                        help="Validated base-frame XYZ upper bounds in metres")
    parser.add_argument("--confirm-existing-franky-collision-defaults", action="store_true", default=True,
                        help=argparse.SUPPRESS)
    parser.add_argument("--no-hand", action="store_true", help="Use the official arm-only model")
    parser.add_argument("--rate", type=float, default=25.0, help="Requested state and scene refresh rate in Hz (5–30)")
    parser.add_argument("--display-delay-ms", type=float, default=300, help="Age at which the GUI labels telemetry delayed")
    parser.add_argument("--idle-state-timeout-ms", type=float, default=2000, help="Idle state RPC timeout")
    parser.add_argument("--active-state-age-ms", type=float, default=300, help="Mock motion state watchdog limit (maximum 300 ms)")
    parser.add_argument("--jog-expiry-ms", type=float, default=750, help="Time from click to dispatch (maximum 750 ms)")
    parser.add_argument("--port", type=int, default=8080, help="Viser localhost port")
    parser.add_argument("--robot-ip", default="192.168.240.55", help="FR3 FCI address as seen by the RT controller")
    args = parser.parse_args(argv)
    args.physical = not (args.mock or args.save_workspace)
    for name, limit in (("display_delay_ms", 2000), ("idle_state_timeout_ms", 2000),
                        ("active_state_age_ms", 300), ("jog_expiry_ms", 750)):
        if not 0 < getattr(args, name) <= limit:
            parser.error(f"--{name.replace('_', '-')} must be greater than 0 and at most {limit}")
    if not 5 <= args.rate <= 30 or not 1 <= args.port <= 65535:
        parser.error("Use a refresh rate from 5 to 30 Hz and a port from 1 to 65535")
    inline_bounds = args.workspace_min_m is not None or args.workspace_max_m is not None
    explicit_sources = sum((inline_bounds, args.workspace is not None, args.saved_workspace))
    if explicit_sources > 1:
        parser.error("Choose one workspace source: inline bounds, --workspace, or --saved-workspace.")
    if args.monitor_only and (not args.physical or explicit_sources):
        parser.error("Use --monitor-only in physical mode and omit workspace options.")
    if inline_bounds and (args.workspace_min_m is None or args.workspace_max_m is None):
        parser.error("Provide both --workspace-min-m and --workspace-max-m.")
    if args.save_workspace and args.saved_workspace:
        parser.error("Use workspace.toml, inline bounds, or --workspace to save a workspace.")

    use_default = (args.physical or args.save_workspace) and not (explicit_sources or args.monitor_only)
    workspace_path = DEFAULT_WORKSPACE if use_default else args.workspace
    try:
        if inline_bounds:
            workspace = Workspace.from_bounds(args.workspace_min_m, args.workspace_max_m)
        elif args.saved_workspace:
            workspace = load_saved_workspace(args.robot_ip, args.no_hand)
        else:
            workspace = Workspace.load(workspace_path) if workspace_path is not None else None
    except FileNotFoundError as exc:
        if args.physical and use_default:
            workspace = None
        else:
            parser.error(f"Workspace file {exc.filename} was not found.")
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    return args, workspace


def main():
    args, workspace = parse_args()
    if args.save_workspace:
        try:
            save_workspace(workspace, args.robot_ip, args.no_hand)
        except (OSError, ValueError) as exc:
            raise SystemExit(f"Could not save workspace: {exc}") from exc
        print(f"Saved workspace bounds to {SAVED_WORKSPACE}")
        return

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    logging.getLogger("trimesh").setLevel(logging.WARNING)
    hand = not args.no_hand
    model = Fr3Model(hand, meshes=True)
    server = viser.ViserServer(host="127.0.0.1", port=args.port)
    server.gui.configure_theme(show_logo=False, show_share_button=False, control_width="large")
    server.gui.main_panel.dock_right()
    server.initial_camera.position = (1.20, -1.00, 0.95)
    server.initial_camera.look_at = (0.15, 0.0, 0.38)
    scene = RobotScene(server, model, workspace)
    closing = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: closing.set())

    def backend(deadline):
        if args.physical:
            return RemoteRobot(args.robot_ip, hand, deadline, monitor_only=workspace is None,
                               idle_timeout=args.idle_state_timeout_ms / 1000)
        return MockRobot(hand)

    worker = RobotWorker(backend, workspace, args.rate, hand, require_workspace=args.physical,
                         display_delay=args.display_delay_ms / 1000, active_age=args.active_state_age_ms / 1000,
                         jog_expiry=args.jog_expiry_ms / 1000)
    panels = {}
    panels_lock = threading.Lock()

    @server.on_client_disconnect
    async def disconnect(client):
        worker.disconnected(client.client_id)
        with panels_lock:
            panels.pop(client.client_id, None)

    @server.on_client_connect
    async def connect(client):
        with client.atomic():
            panel = build_panel(client, worker, args.physical, hand)
        worker.connected(client.client_id)
        with panels_lock:
            panels[client.client_id] = panel

    try:
        while not closing.is_set():
            view = worker.view()
            scene.render(view)
            with panels_lock:
                current_panels = tuple(panels.values())
            for panel in current_panels:
                panel(view, scene.measurement, scene.fk_delta, scene.tcp_delta)
            closing.wait(1 / args.rate)
    except KeyboardInterrupt:
        pass
    finally:
        worker.close()
        server.stop()


if __name__ == "__main__":
    main()
