# FR3 Cartesian jog

The Viser app pairs six hold-to-jog Cartesian axes with a live 3D Franka Research 3 model. It starts with jogging disabled and serves the UI on `127.0.0.1`. The official FR3 arm and white Franka Hand meshes ship with the project. Use `--no-hand` for a bare flange. [Robot description provenance](assets/fr3/SOURCE.md)

## Setup

The project requires Python 3.11 or newer and uses Python 3.12 by default. Install Git and uv, then run the commands below from the repository root. uv can install the default Python version and uses `uv.lock` to create `.venv`. The lockfile pins the Franky client to a specific upstream Git commit. [uv installation](https://docs.astral.sh/uv/getting-started/installation/)

```bash
uv sync --locked
```

## Mock mode

```bash
uv run --locked python cartesian_jog.py --mock
```

Open `http://127.0.0.1:8080`. Click **Enable Jogging**, then hold an axis button to move and release it to stop. Drag to orbit, scroll to zoom and right-drag to pan. A mock IK solve generates the simulated joint motion. Mock mode needs neither an SSH tunnel nor an import of `franky`.

```bash
uv run --locked python -m unittest discover -s tests -v
```

## Physical mode

Physical mode is the default. The Franky `Robot` constructor applies collision thresholds when it connects, including in monitor-only mode. Verify that these thresholds match the lab's approved FCI profile before starting a physical session. Franky 2.1.0 defaults to **20 N·m joint torque and 30 N Cartesian force**. [Franky 2.1.0 constructor](https://timschneider42.github.io/franky/api/generated/franky.Robot.html)

### Monitor the robot before configuring jogging

```bash
./connect.sh start
uv run --locked python cartesian_jog.py --monitor-only
```

Monitor-only mode displays the measured robot state and disables jogging. Physical mode also starts in monitor-only mode if the default workspace file is missing and you supply no workspace options. Open `http://127.0.0.1:8080` and read **X, Y, Z (mm)** for the current configured EE position in the robot base frame.

**State read (ms)** reports workstation RPC duration. **Telemetry age (ms)** measures time since that read began. **Delayed telemetry** is informational when physical jogging is available. Physical jogs accept successful state reads with repeated timestamps.

| Option | Default | Purpose |
| --- | --- | --- |
| `--display-delay-ms` | 300 | Mark the displayed telemetry as delayed. |
| `--idle-state-timeout-ms` | 2000 | Wait for an idle telemetry RPC before declaring a fault. |
| `--jog-expiry-ms` | 750 | Discard a Home request that cannot start on the controller before its deadline. |

Control RPCs and active telemetry use a 500 ms transport timeout. The controller checks for idle, stationary, error-free state before starting a move. During a held jog, it checks the measured end-effector position and a short projection along the requested direction against the workspace before renewing the velocity command. Each renewal limits its moving waypoint to the time remaining on the latest 250 ms hold signal, then commands zero velocity. [Franky Cartesian velocity waypoints](https://timschneider42.github.io/franky/api/generated/franky.CartesianVelocityWaypoint.html)

### Enable physical jogging

Franka publishes an 855 mm maximum flange reach and FCI joint and motion limits. The app's workspace box describes the permitted **configured EE** position range in your installation. Establish it from the lab's mounting, fixtures, clearances and fitted tool. [FR3 dimensions and workspace](https://franka.de/hubfs/Product%20Manual%20Franka%20Research%203_R02210_1.5.2_EN.pdf#page=52), [FCI limits](https://frankarobotics.github.io/docs/robot_specifications.html#limits-for-franka-research-3-fr3)

By default, physical mode loads `workspace.toml` from the directory containing `cartesian_jog.py`. Put the validated limits in top-level `min_m` and `max_m` arrays. Use X, Y, Z order in metres. Each minimum must be strictly below its corresponding maximum. Check that the measured starting point lies inside this box. Close the monitor before starting a new physical session.

```bash
uv run --locked python cartesian_jog.py
```

**Save the bounds once**

```bash
uv run --locked python cartesian_jog.py --save-workspace \
  --workspace-min-m "$X_MIN_M" "$Y_MIN_M" "$Z_MIN_M" \
  --workspace-max-m "$X_MAX_M" "$Y_MAX_M" "$Z_MAX_M"

uv run --locked python cartesian_jog.py --saved-workspace
```

Saving records the checked bounds locally without opening a robot session. Use the saved box for the same installation and tool setup. The app checks the robot address and `--no-hand` setting when loading it. If the installation or tool changes, verify the bounds again before using them.

**Inline workspace bounds**

```bash
uv run --locked python cartesian_jog.py \
  --workspace-min-m "$X_MIN_M" "$Y_MIN_M" "$Z_MIN_M" \
  --workspace-max-m "$X_MAX_M" "$Y_MAX_M" "$Z_MAX_M"
```

**Use a different workspace file**

```bash
uv run --locked python cartesian_jog.py --workspace other-workspace.toml
```

Use `FRANKY_SSH_TARGET=taco@<current-controller-Wi-Fi-IP> ./connect.sh start` if the DHCP address changes. When finished, close the app before running `./connect.sh stop`. The SSH tunnel forwards workstation `127.0.0.1:18861` to `franka-ctrl` loopback port `18861`. The workstation uses the existing `franky-client` proxy and the controller's running `franky-remote.service`. The controller creates the Franky `Robot` for `192.168.240.55` and runs the FCI loop with its usual real-time enforcement. The Viser process uses a single RPC worker and checks completion of finite Franky motions. [Franky Remote](https://github.com/kvasios/franky-remote), [Franky motion API](https://timschneider42.github.io/franky/api/generated/franky.Robot.html)

Confirm the displayed robot mode, joints and EE pose before enabling jogging. Hold an **X**, **Y**, **Z**, **Roll**, **Pitch**, or **Yaw** direction to move and release to stop. Translation speed defaults to 1 mm/s and is adjustable from 0.1 to 20 mm/s. Rotation speed defaults to 1°/s and is adjustable from 0.1 to 5°/s. Relative dynamics ranges from 0.01 to 0.05 and defaults to 0.05. Base-frame rotations pivot at the configured EE about stationary base axes. Tool-frame motions use the current configured EE axes. After a normal release, the tab keeps control and a new press starts the next move once the arm has settled. A software stop, hold timeout, browser disconnect, robot error, or measured pose outside the workspace releases control. `--rate` sets the requested refresh rate from 5 to 30 Hz, with 25 Hz by default and actual throughput subject to RPC latency.

**Home** moves to the libfranka example's fixed joint configuration of `0°, −45°, 0°, −135°, 0°, 90°, 45°` in J1–J7 order. Home reads both speed sliders when pressed. The lower percentage of slider travel scales joint dynamics linearly from 0.01 to 0.05. Set both sliders to maximum for 0.05. The joint move does not enforce Cartesian speed limits. The controller checks the calculated end-effector target against the configured workspace. Check the arm's return path before pressing **Home**. [libfranka example](https://github.com/frankarobotics/libfranka/blob/main/examples/generate_joint_position_motion.cpp), [Franky JointMotion](https://timschneider42.github.io/franky/api/generated/franky.JointMotion.html)

### Reading the scene

- The arm follows `RobotState.q`, mapped to `fr3_joint1` through `fr3_joint7`. The Hand's opening maps to half the measured width on `fr3_finger_joint1`, with `fr3_finger_joint2` following the URDF mimic rule. The Hand is sampled separately between arm motions. If width is unavailable, the panel marks the open fingers as a display fallback. After a timeout, the worker waits at least two seconds and retries while the arm is idle.
- The short, white-origin frame follows `RobotState.O_T_EE`. The longer, gold-origin frame retains the latest dispatched target. The wrench is Franka's estimated external force and torque at the stiffness frame, expressed in the base frame.
- In the URDF, `fr3_link8` is the flange, `fr3_hand` is the Hand body rotated −45° about flange Z, and `fr3_hand_tcp` is 103.4 mm along the Hand's Z axis. The control and measured frames use the controller's configured EE. **URDF FK error** compares `FK(q, flange) × F_T_EE` against measured `O_T_EE`. **Nominal TCP delta** compares that configured EE with the URDF nominal Hand TCP or bare flange. Verify these readings for the fitted tool before the first jog. Physical residuals depend on the robot model and calibration.
- Franky `Affine` and SciPy use XYZW quaternions. Viser scene transforms use WXYZ. Physical startup verifies the remote `Affine` convention with a non-motion transform. [Franky Affine](https://timschneider42.github.io/franky/api/generated/franky.Affine.html), [Viser URDF example](https://viser.studio/main/examples/demos/urdf_visualizer/)

### Stop and operating limits

**Stop Motion** disarms the tab and requests a controlled stop in the active motion's control mode. Keep the physical stop accessible. Browser disconnect also disarms the controlling tab and requests a stop. A timeout while reading the controller clock discards that click before a motion request is sent. A timeout after the motion request is sent latches a fault and triggers a stop attempt because the controller may have started the move. A stalled startup or lost connection requires restarting the app and enabling explicitly again. The app does not recover Franka errors or resume an interrupted target.

Wi-Fi or SSH loss can prevent the controller from receiving a client stop request. A held jog then finishes its last timed waypoint and decelerates to zero. A dispatched Home move may run to completion. Use physical supervision for every move. The URDF scene and workspace box support operator feedback. Their checks apply to the configured EE origin and do not provide safety-rated workspace enforcement or collision avoidance for the arm, fingers, tool or swept path.
