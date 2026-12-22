# Franka Emika Robot control (FER)

ROS 2 Jazzy / C++17 control stack for the seven-joint Franka Emika Panda, with a
task-priority kinematic controller, a joint dynamic controller, a direct libfranka
driver, and a simulator.

[Build](#dependencies-and-build) · [Run the simulator](#run-the-simulator) ·
[Hardware](#hardware) · [Commands](#commands-and-monitoring) · [Architecture](docs/architecture.md)

## Control chain

A client sends a goal through the [ControlCommand service](fer_msgs/srv/ControlCommand.srv).
The controllers use joint and tool feedback from the selected backend on each cycle.

| Stage | What it does | Output |
| --- | --- | --- |
| 1. Kinematic controller | The state machine selects an action. Task-priority inverse kinematics (TPIK) resolves its tasks in priority order. | Seven joint velocities on `/fer/ctrl/ctrl_data` |
| 2. Reference generator | `dynamic_control_node` shapes the velocity request at 500 Hz using the configured limits. | Joint positions, velocities and accelerations on `/fer/ctrl/dynamic_control` |
| 3. Driver or simulator | `DynamicController::ComputeTorques()` evaluates the control law using the references and measured joint state. | Seven torque commands, passed to libfranka as `franka::Torques` on hardware |

The hardware driver computes torques at 1 kHz using the current mass matrix and
Coriolis vector. Both backends publish feedback on `/fer/state/state_data`.

The two controller configurations are:

- [kcl_fer.conf](fer_ctrl/conf/kcl_fer.conf) sets [goal tolerances](#goal-feedback-and-tolerances),
  timeouts, tasks, gains, priority levels, actions and park/unpark postures.
- [dcl_fer.conf](fer_ctrl/conf/dcl_fer.conf): computed-torque or joint-impedance
  control, joint gains, reference velocity/acceleration/jerk limits, torque limits,
  and torque-rate limits.

## Dependencies and build

On Ubuntu 24.04, run the dependency installer from this repository root as your
regular user. It uses `sudo` to install system packages and libraries.

```bash
./scripts/install_dependencies.sh
```

The script installs ROS 2 Jazzy, colcon, and the dependencies declared in the ROS
package manifests. It runs the [GRAAL HTTPS installer](https://github.com/GRAAL-Lab/graal_utils/blob/main/scripts/install_update_graal_libs_https.sh),
which installs or updates `rml`, `fsm`, `ctrl_toolbox`, `tpik`, `ikcl`, and the other
GRAAL libraries using checkouts under `~/graal_ws`. It also builds and installs
libfranka 0.9.2 under `/usr/local`.

For hardware, use a libfranka release compatible with the Panda firmware. This
driver's build was verified with
[libfranka 0.9.2](https://github.com/frankarobotics/libfranka/releases/tag/0.9.2).
Use the [0.9.2 API headers](https://github.com/frankarobotics/libfranka/tree/0.9.2/include/franka)
and [0.9.2 examples](https://github.com/frankarobotics/libfranka/tree/0.9.2/examples)
as the driver API references.

The driver links `Franka::Franka`. CMake requests a minimum version of 0.9 through
`find_package(Franka 0.9 REQUIRED)`; 0.9.2 is the build-verified baseline.
Other releases, including 0.15.0, have not been verified for this stack.

Before launching on hardware, check the [real-time kernel and scheduling
permissions](#real-time-setup). The dependency installer leaves these host
settings unchanged.

Run from this repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
```

If you manage libfranka separately, run the installer with `--sim-only`. For a
custom libfranka installation, append
`-DFranka_DIR=/path/to/lib/cmake/Franka` to the CMake arguments.

To build for simulation without libfranka:

```bash
./scripts/install_dependencies.sh --sim-only
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DFER_BUILD_HARDWARE=OFF
source install/setup.bash
```

The GRAAL controller libraries are required in both builds. Source the installed
workspace in each terminal. Tests are disabled by default. If an existing build
directory has testing enabled, add `-DBUILD_TESTING=OFF` to the CMake arguments
once to update its cached setting.

## Run the simulator

In the first terminal, launch the simulator and both controllers. Add
`rviz:=true` to this command for the [interactive arm view](#rviz-tool-control).

```bash
ros2 launch fer_bringup fer.launch.py
```

### Enable and check control

In a second terminal, source `install/setup.bash` from the directory where you
ran `colcon build`. The examples assume the default namespace `fer`. If ROS 2
cannot determine a topic type at startup, wait a few seconds for discovery
and retry the command.

The controller starts in `disabled`. To start torque control without sending a
motion goal, set the `command_type` field of a `ControlCommand` request to
`enable`. In simulation, first check that the backend reports `ready` as
true. On [hardware with a handheld switch](#handheld-enabling-switch),
you can request enable before the robot is ready.

```bash
ros2 topic echo /fer/state/state_data --once --field ready
```

```bash
ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand "{command_type: enable}"
```

`success=True` means the controller accepted the request. If rejected, check
the response's `res` field. In simulation the controller goes from `disabled`
through `enabling` to `idle`. Before sending a [motion command](#commands-and-monitoring),
check for `idle` and `control_active` true. Repeat these snapshots if still enabling.

```bash
ros2 topic echo /fer/ctrl/ctrl_data --once --field ctrl_state
ros2 topic echo /fer/state/state_data --once --field control_active
```

When finished, end torque control and repeat the checks above. Wait for
`disabled` and `control_active` false before shutting down the launch process.

```bash
ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand "{command_type: disable}"
```

## Hardware

Physical robot operation has not been validated here. Check the configured
park and unpark postures and obstacle planes against the workspace and tool.

### Real-time setup

Run both checks in the terminal you will use to launch ROS 2.

```bash
cat /sys/kernel/realtime  # Expected: 1 (PREEMPT_RT is active)
ulimit -r                 # Expected: 99 (maximum real-time priority)
```

If the kernel check fails, follow [Franka's real-time kernel setup](https://frankarobotics.github.io/docs/doc/libfranka/docs/real_time_kernel.html).
If both checks pass, continue to [Connect to the robot](#connect-to-the-robot).

#### Fix `unable to set realtime scheduling: Operation not permitted`

If the kernel check returns `1` but `ulimit -r` returns `0`, the driver can
connect and publish feedback. The failure occurs when libfranka requests
FIFO priority 99 to start torque control. The ROS `recover` command cannot
change [Linux scheduling permissions](https://frankarobotics.github.io/docs/doc/libfranka/docs/real_time_kernel.html#allowing-real-time-permissions).

On Ubuntu, run this once for the operator account. Replace `graal` in both
places if your username differs. This sets the soft and hard real-time
priority limits for **all programs run by that account**.

```bash
echo "graal - rtprio 99" | sudo tee /etc/security/limits.d/90-fer-graal.conf
```

**Log out of all sessions for that account**, including SSH. Wait at least
15 seconds before logging back in. By default, [systemd keeps the user
manager running for 10 seconds after logout](https://man7.org/linux/man-pages/man5/logind.conf.5.html#OPTIONS).
Logging back in too quickly can leave GNOME and VS Code terminals with
the old limit. Verify the new limit in the terminal that will launch ROS 2.

```bash
ulimit -r
# Expected output: 99
```

If the terminal still prints `0`, check what the systemd user manager
passes to new processes.

```bash
systemctl --user show -p DefaultLimitRTPRIO -p DefaultLimitRTPRIOSoft
```

If both values are still `0` despite the correct login rule, save your work
and reboot to start a fresh user manager. Verify `ulimit -r` again.

Once the limit is `99`, source `install/setup.bash` again and relaunch ROS 2
as the operator. Keep `enforce_realtime: true` in [driver.yaml](fer_driver/conf/driver.yaml).

### Connect to the robot

**Before launching ROS 2**, open Franka Desk and select **Activate FCI** in
the sidebar (required on robot system version 4.2.0 and later). The arm and
gripper connect to the Franka Control Interface (FCI) at launch, even while
the controller is `disabled`. The ROS `enable` command requests torque control
over an existing connection. Before requesting torque control, make sure the
brakes are unlocked in Desk.

Launch with the robot's IP address. Add `with_gripper:=false` for an arm
without the Franka hand.

```bash
ros2 launch fer_bringup fer.launch.py isSim:=false robot_ip:=130.251.6.11
```

**If you see `FCI connection refused`**, stop the launch with Ctrl+C.
Check that FCI is active in Desk. If the option is missing, check
**Settings → System → Installed Features** for FCI and see
[Franka's troubleshooting guide](https://frankarobotics.github.io/docs/troubleshooting.html).
Once FCI is active, rerun the launch command. The gripper exits on refusal
and the arm driver does not retry. Neither `recover` nor `enable` reconnects it.

### Handheld enabling switch

With the XY2-AU1 released (**white light**), you can send this request
from a second terminal after sourcing the workspace.

```bash
ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand "{command_type: enable}"
```

With fresh, error-free user-stop feedback, the request succeeds and the
controller goes straight to `idle`. **You only need to send `enable` once.**
The controller stays enabled across normal switch releases.

| Switch event | Controller | Arm |
| --- | --- | --- |
| Enable with the switch released (white) | `idle`, `control_enabled=true` | Torque control off. Motion requests are rejected. |
| Robot grants permission (blue) | `enabling` until the driver acknowledges, then `idle` | Torque control starts automatically and holds the measured joint positions. |
| Release during a move | Returns to `idle`, still enabled | The torque session ends and the move is cancelled. |
| Restore permission | No new `enable` needed | Holds the current pose. Send a new command to move. |

An already parked arm stays parked across a switch cycle. The driver reads
robot mode feedback and cannot identify which device granted permission.
Follow the [Franka Emika Robot manual](https://download.franka.de/Product-Manual-Franka-Emika-Robot_EN_10_2021.pdf#page=75)
and verify the workspace is clear before permitting motion. Check
[`control_active` and the controller state](#enable-and-check-control)
before sending a new command. A rejected or interrupted move is never replayed.

If feedback pauses while libfranka ends the torque session, the watchdog
inhibits output after `feedbackTimeout` (0.20 s). You may briefly see
`disabling`. When the driver confirms the switch stopped that same session,
the controller returns to enabled `idle` or `parked`. An unconfirmed interruption
requires an explicit `enable` after the problem is resolved. The terminal
shows the reason for entering `disabling`.

Use `disable` to turn off the controller and prevent torque control from
starting when permission returns.

```bash
ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand "{command_type: disable}"
```

### Stopping and recovery

If the controller enters `fault`, read the reason in the terminal or query
it with `ros2 topic echo /fer/ctrl/ctrl_data --once --field status`.

The [enable and disable commands](#enable-and-check-control) do not operate power or brakes.
On disable, the controller inhibits new motion
and the reference decelerates. The controller stays in `disabling` until fresh
feedback confirms torque control has stopped. If confirmation takes longer
than `disableTimeout` (default 5 seconds), the controller enters `fault`.

After control stops, `recover` requests `automaticErrorRecovery()` on a
connected arm. Recovery and reconnection never resume an old motion.

## Launch configuration

Select controller configurations explicitly:

```bash
ros2 launch fer_bringup fer.launch.py \
  kcl_config:=/absolute/path/kcl_fer.conf \
  dcl_config:=/absolute/path/dcl_fer.conf
```

The same `dcl_config` is passed to the dynamic node and selected backend.
Configuration files are loaded at startup; restart the stack after changing them.

ROS parameters for frames and driver/simulator settings remain in
`fer_ctrl/conf/controller.yaml`, `fer_driver/conf/driver.yaml`, and
`fer_sim/conf/simulator.yaml`. Top-level launch also accepts `controller_config`,
`driver_config`, `simulator_config`, and `namespace` (default `fer`).

The simulator's `tool_offset` parameter sets the flange-to-tool distance in metres.
It defaults to `fer::DEFAULT_TOOL_OFFSET` in `fer_model/franka_arm_model.hpp`; set
`tool_offset` in the simulator YAML to override it. All `FrankaArmModel` instances
use this shared default. The controller takes the actual tool
transform from driver or simulator feedback.

### Real-time and simulated-time options

Bringup controls the backend and clock mode with `isSim` (default `true`).
`isSim:=true` launches the simulator; `isSim:=false` selects the hardware backend.
The simulation speed is controlled by `simTimeScale` (default `1.0`):

```bash
# Simulation at twice the target real-time speed:
ros2 launch fer_bringup fer.launch.py isSim:=true simTimeScale:=2.0
```

`use_sim_time` and `get_clock()` are ROS 2-provided mechanisms; the application
does not implement its own clock selection. A ROS 2 node has a ROS clock, which
is what `get_clock()` returns. When the node's built-in `use_sim_time` parameter
is `true`, ROS 2 makes that clock follow messages on `/clock`. When it is
`false`, the ROS clock uses system time and ignores `/clock`.

In this stack, `isSim` sets `use_sim_time` for the controllers and visualizer.
The Kinematic Controller creates its periodic timer using `get_clock()`, so the
timer is driven by ROS time: in simulation it follows `/clock`; in hardware mode
it follows system time. The simulator is the `/clock` publisher; the hardware
driver does not publish that topic. For nodes started individually, pass
`-p isSim:=true` to the controllers and visualizer to follow the simulator's
clock. The simulator itself defaults to simulation mode.

`simTimeScale` changes how quickly the simulator publishes clock advances in
wall time, not the simulated time step size. Each simulator tick advances ROS
time by `1 / loop_rate` seconds, and the wall-timer period between ticks is
`1 / (loop_rate * simTimeScale)` seconds. Consequently, a ROS-time controller
timer configured for a fixed simulated-time period is scheduled more often per
wall-clock second as the simulation scale increases. This is a target speed and
depends on the machine keeping up. The scale must be finite and positive.

## Commands and monitoring

[Enable control](#enable-and-check-control) first. Try one example at a time
in simulation. Wait for `idle` between moves, or `parked` before `unpark`.
Joint indices run from 0 to 6. Angles and RPY use radians, distances and
gripper width use metres, and grasp force uses newtons.

```bash
# Rotate the first joint by 0.1 rad.
ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand \
  "{command_type: move_joint_i_pos, joint_index: 0, joint_setpoint: [0.1], move_type: relative}"
```

```bash
# Move the tool 2 cm along the positive base Z axis.
ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand \
  "{command_type: move_cartesian, move_type: relative, frame_type: 1, target_position: [0.0, 0.0, 0.02]}"

ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand "{command_type: stop}"
ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand "{command_type: park}"
ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand "{command_type: unpark}"

ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand \
  "{command_type: gripper_move, gripper_setpoint: 0.04, gripper_speed: 0.05}"
```

Other commands: `move_joints_pos`, `move_joints_vel`, `move_joint_i_vel`,
`recover`, `gripper_grasp`, `gripper_home`, and `gripper_stop`.
Full joint requests require seven values. Refresh velocity commands before
`velocityCommandTimeout` expires; otherwise the controller returns to idle.
Position and Cartesian moves use `moveTimeout`.

Cartesian frames are EE=0 and BASE=1. Absolute poses use BASE. Relative BASE
requests add a base-frame translation and premultiply the rotation; relative EE
requests postmultiply the tool transform.

Park/unpark move to configured joint postures. Check these postures and the
configured obstacle planes against the installed workspace and tool.
The software `stop` command is separate from the physical emergency-stop system.

### Goal feedback and tolerances

A successful `ControlCommand` response means the controller accepted the request.
When a position move finishes, the terminal reports **goal reached** or
**move timed out**, with the measured errors and limits. Read the latest
status and monitor live errors from a second terminal.

```bash
ros2 topic echo /fer/ctrl/ctrl_data --once --field status
ros2 topic echo /fer/ctrl/task_status
```

For example, a completed Cartesian move can report
`Cartesian goal reached. Position error 0.0016 m (limit 0.002 m), rotation error 0.007 rad (limit 0.01 rad).`
The status message remains available in idle until another command or event
updates it. The live error fields return to zero in idle. A cancelled move
also returns to idle, so check the status to distinguish the outcomes.

Set these positive values in [fer_ctrl/conf/kcl_fer.conf](fer_ctrl/conf/kcl_fer.conf).
Both measurements for a move must be **strictly below** their limits on the same cycle.

| Move | Measurement | Setting | Default |
| --- | --- | --- | --- |
| Cartesian | Tool position error norm | `linearErrorThreshold` | 0.002 m (2 mm) |
| Cartesian | Tool rotation error norm | `angularErrorThreshold` | 0.01 rad |
| Joint position, park, unpark | Largest absolute joint error | `jointErrorThreshold` | 0.01 rad |
| Joint position, park, unpark | Largest absolute measured joint speed | `jointVelocityThreshold` | 0.03 rad/s |

`moveTimeout` defaults to 30 s. If the move times out, the controller requests
zero velocity and returns to idle. A timeout does not count as reaching the goal.
The separate `maxTrackingError` in [dcl_fer.conf](fer_ctrl/conf/dcl_fer.conf)
limits the joint tracking correction to 0.10 rad by default. It does not trigger
goal completion or a tracking fault.

Restart with [`kcl_config`](#launch-configuration) pointing to the edited file.
If you use the default installed copy, rebuild `fer_ctrl` first unless your
installation links to the source file.

### Monitor control

Each command streams until you press Ctrl+C.

```bash
# Configured action, ordered priority levels and task names:
ros2 topic echo /fer/ctrl/tpik_action
# Per-task activation functions and reference rates:
ros2 topic echo /fer/tasks/JointsLimit
# Dynamic references and actual commanded torques:
ros2 topic echo /fer/ctrl/dynamic_control
ros2 topic echo /fer/state/state_data
```

## Optional TCP bridge

```bash
ros2 launch fer_bringup fer.launch.py with_tcp:=true tcp_port:=9999
```

The default address is `127.0.0.1`; `tcp_host` selects another address.
The C++ bridge follows a protocol/parser/command-loop/feedback-loop
organization. Its installed [armprotocol.h](fer_tcp_bridge/include/fer_tcp_bridge/armprotocol.h)
defines command IDs, reports and packed structures. Each packet contains three
little-endian `uint32` fields (`destination`, `msgId`, payload `length`), followed
by the payload. Length excludes the 12-byte header. Joint positions and efforts
contain seven values; six-joint commands are rejected.

This sends a stop command and reads the binary report stream:

```bash
ros2 run fer_tcp_bridge dummy_client_node --ros-args \
  -p port:=9999 -p command:=stop -p max_reports:=10
```

Leaving `command` empty makes the dummy client monitor feedback. The bridge
streams controller status, seven joint positions plus gripper opening, measured
tool pose, joint efforts and gripper grasp state. Command-service results are
logged; completion is observed through the report stream. Angles use radians,
positions use metres, gripper opening uses percent, and grasp force uses newtons.
The original `MOTORS_CURRENT` report ID now carries Franka joint torque in Nm.

### UDP references controlled over TCP

The same bridge binds a UDP socket, initially off. Enable the arm and wait for
`idle`, then send the header-only TCP command `UDP_REFERENCE_ENABLE` (ID **19**).
The TCP report `UDP_REFERENCE_STATUS` (ID **6**) acknowledges the session:
its payload is little-endian `<QII`: a nonzero `uint64` session token, a `uint32`
state (`0=off`, `1=armed`, `2=streaming`, `3=stopping`), and the `uint32` UDP port.
Off/stopping reports contain token zero. Enable requires fresh, enabled, idle control
and no outstanding bridge service requests. Repeating enable during a session
reports its existing token without extending its watchdog.

Another process can now send references to that UDP port. Each datagram is one
24-byte little-endian header (`<IHHQQ`), followed by IEEE float64 values:

| Field | Type | Value |
| --- | --- | --- |
| magic | uint32 | `0x55524546` (bytes `FERU`) |
| version | uint16 | `1` |
| reference type | uint16 | `1` joint position, `2` joint velocity, `3` Cartesian pose |
| session | uint64 | Token acknowledged over TCP |
| sequence | uint64 | Strictly increasing within the session; first may be zero |
| values | float64[] | Seven joint positions (rad), seven joint velocities (rad/s), or six absolute BASE `x,y,z,roll,pitch,yaw` values (m/rad) |

Joint datagrams are exactly **80 bytes**; Cartesian datagrams are **72 bytes**.
The first valid sender's address and source port are pinned for the session.
Malformed, nonfinite, duplicate, reordered, wrong-session and other-sender
packets are discarded and do not refresh the watchdog. A restarted producer
must obtain a new session through TCP.

The bridge polls UDP at `udp_reference_rate` (default **250 Hz**), coalesces each
bounded receive batch to its newest reference, and keeps at most one reference
service request in flight plus one unsent reference. References pass through
`ControlCommand`, preserving controller state checks, limits, TPIK tasks and
dynamic reference shaping. These are streamed controller setpoints, with ROS
service latency; this interface does not expose raw torque control or a hard
real-time servo transport. Other direct ROS clients can still issue commands;
ownership arbitration applies to commands entering this bridge.

TCP feedback and gripper commands continue during UDP streaming. TCP arm motion
is rejected while UDP owns the arm. Header-only `UDP_REFERENCE_DISABLE`
(ID **20**) revokes the session and queues `stop`; wait for UDP state `off`
and controller state `idle` before
resuming TCP motion. TCP stop, disable, recover, park, unpark or enable commands
also revoke UDP ownership. TCP disconnection, controller reference rejection,
inactive/faulted control, stale feedback, or no valid UDP packet for
`udp_timeout` (default **0.3 wall seconds**, including before the first packet)
revoke the session and request stop. Unsent references are discarded; stop uses
the same ROS client as references to preserve request order. A new session is
fenced until outstanding requests finish. The watchdog and TCP socket polling
continue when simulated ROS time pauses. The controller's own velocity and
driver watchdogs remain in effect.

Configure the endpoints and timing at launch:

```bash
ros2 launch fer_bringup fer.launch.py with_tcp:=true \
  tcp_port:=9999 udp_port:=10000 udp_reference_rate:=250.0 udp_timeout:=0.3
```

`udp_host` defaults to `tcp_host` (`127.0.0.1`); bind another address to receive
from a remote producer. Node parameters are `host`, `port`, `udp_host`,
`udp_port`, `udp_reference_rate`, and `udp_timeout`. The timeout must be at least
two polling periods. The protocol is intended for trusted networks; session
tokens distinguish sessions and do not provide encrypted transport.

The standard-library [Python example](fer_tcp_bridge/examples/udp_references.py)
demonstrates separate TCP-owner and UDP-producer processes. With the simulator
launched as above, run from this repository root:

```bash
ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand "{command_type: enable}"
# Once idle, start a producer waiting for the TCP owner's session file:
python3 fer_tcp_bridge/examples/udp_references.py send \
  --session-file /tmp/fer_udp_session.json --type joint-velocity \
  --values 0.05 0 0 0 0 0 0 --duration 5 &
python3 fer_tcp_bridge/examples/udp_references.py control \
  --session-file /tmp/fer_udp_session.json
```

The owner holds TCP open and writes the acknowledged token/port to the JSON
file; the producer reads it and transmits independently. When the producer
finishes, the watchdog stops motion and the owner removes the session file.
The installed example is in `share/fer_tcp_bridge/examples/`.

## RViz tool control

Launch with `rviz:=true` to display the arm, seven joint markers, the base and
the avoidance planes from the selected `kcl_config`. The interactive tool marker
starts at the measured tool pose. Drag its translation or rotation handles and
release to submit an absolute BASE Cartesian goal through `ControlCommand`.
Feedback must be fresh and control enabled for motion to be accepted.

The default **Interact** tool supports both marker handles and camera navigation.
Drag empty space with the left mouse button to orbit, use the wheel to zoom,
and middle-drag or Shift+left-drag to pan. Select **Move Camera** to navigate
even when the pointer is over a marker. Camera navigation does not require
the robot controller to be enabled.

Interactive marker updates use `interactive_marker_rate` in
`fer_ctrl/conf/controller.yaml` (default 20 Hz, range 1..30 Hz) on a wall timer,
so accelerated simulation cannot overrun RViz's 30 FPS marker subscription.
Physics, controller timing, watchdogs and TF timestamps still use the selected ROS clock.

The visualizer publishes the TF chain
`panda_link0 -> panda_joint1 -> ... -> panda_joint7`, with each joint transform
relative to its predecessor, and a base-relative `ctrl_frame` preview while dragging.
During Cartesian motion, the kinematic
controller publishes the configured `goal_frame` (default `goal`) alongside the
measured tool frame. RViz topics are relative to the selected ROS namespace.

## Packages and source layout

| Package | Responsibility |
| --- | --- |
| `fer_msgs` | ROS 2 commands, feedback, dynamic references, task status and TPIK action messages |
| `fer_model` | `FrankaArmModel`, the RML arm model shared by the controller, simulator and visualizer |
| `fer_ctrl` | Kinematic controller, command/state classes, configuration loaders and dynamic controller |
| `fer_driver` | libfranka arm torque driver and independent gripper node |
| `fer_sim` | Joint-dynamics simulator, RViz geometry, joint TFs and interactive tool control |
| `fer_tcp_bridge` | Binary TCP commands/feedback and TCP-owned UDP reference streaming |
| `fer_bringup` | Complete hardware/simulation launch and RViz configuration |

Headers and implementations are separated into `include/<package>/` and
`src/<package>/`. Commands and states follow a `GenericCommand` and
`GenericState` organization. `InitializeROSInterfaces` creates node interfaces,
`Handle...` methods process messages or services, `Run` advances one cycle,
and `Publish...` methods publish results. The core creates tasks in `CreateTasks`
and wires state dependencies and permissions in `ConfigureStateMachine`.
Executable source files contain the ROS initialization and spin loop.
[.clang-format](.clang-format) records the common C++ style.

Headers document function behavior, units, frames, timing and failure results
using Doxygen comments. Generate the API reference from this repository root:

```bash
doxygen Doxyfile
# Open docs/api/html/index.html
```

See [the editing guide](docs/development.md) for the main extension points.

See [the architecture](docs/architecture.md) for the state machine, controller
equations, ROS interfaces, and realtime boundary.

## Validation and limits

To build and run the tests, install `ament_cmake_gtest` and enable testing
explicitly:

```bash
colcon build --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
colcon test --return-code-on-test-failure
colcon test-result --verbose
ROS_DOMAIN_ID=171 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 tests/test_simulation.py
ROS_DOMAIN_ID=172 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 tests/test_udp_bridge.py
```

Tests exercise task gains, enable flags, conflicting priorities, plane avoidance,
kinematics, state transitions, dynamic control laws, torque/rate limits, reference
shaping, ROS 2 launch, TCP/UDP commands, UDP ownership/watchdogs/replay rejection,
and loss of either controller. The UDP socket tests use a fake controller and
exercise network polling with a paused ROS clock.

The simulator uses configurable diagonal joint inertia and viscous damping,
with gravity compensation assumed. It is a control-pipeline test model, without
full Panda dynamics, contacts, collision geometry or grasped objects.
Hardware uses the live libfranka mass, Coriolis, TCP and Jacobian data.
The geometric model and joint limits target Panda; FR3 is not supported by this
configuration. Physical robot operation has not been validated here.
