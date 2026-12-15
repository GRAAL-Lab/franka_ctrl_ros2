# Franka Emika Robot control (FER)

ROS 2 / C++17 control stack for the seven-joint Franka Emika Panda, with a
task-priority kinematic controller, a joint dynamic controller, a direct libfranka
driver, and a simulator.

## Controller configuration

The two controller configurations are:

- [kcl_fer.conf](fer_ctrl/conf/kcl_fer.conf): tasks, activation parameters, gains,
  saturations, priority levels, actions, state/action mappings, and park/unpark postures.
- [dcl_fer.conf](fer_ctrl/conf/dcl_fer.conf): computed-torque or joint-impedance
  control, joint gains, reference velocity/acceleration/jerk limits, torque limits,
  and torque-rate limits.

The control chain is:

```text
ControlCommand -> KinematicController / FSM / TPIK
               -> joint velocity reference
               -> DynamicControlNode / reference generator
               -> joint position, velocity and acceleration references
               -> DynamicController::ComputeTorques() in the driver
               -> franka::Torques
```

`dynamic_control_node` runs the ROS reference generator at 500 Hz.
The hardware driver evaluates the dynamic control law at libfranka's 1 kHz rate
using the current measured joints, mass matrix, and Coriolis vector.
The simulator uses the same dynamic-controller library.

## Packages and source layout

| Package | Responsibility |
| --- | --- |
| `fer_msgs` | ROS2 commands, feedback, dynamic references, task status and TPIK action messages |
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

## Dependencies and build

Run the dependency installer from this repository root as your regular user.
It uses `sudo` to install system packages and libraries. It selects ROS 2 Foxy
on Ubuntu 20.04 and ROS 2 Jazzy on Ubuntu 24.04. Foxy reached end of life in May
2023. [ROS platform support](https://reps.openrobotics.org/rep-2000/#foxy-fitzroy-may-2020-may-2023)

```bash
./scripts/install_dependencies.sh
```

The script installs ROS 2, colcon, and the dependencies declared in the ROS
package manifests. On Ubuntu 20.04 it builds the five GRAAL libraries used by FER
and links `ctrl_toolbox` against Focal's GeographicLib. On Ubuntu 24.04 it runs
the upstream installer, which uses checkouts under `~/graal_ws`. Both versions
build libfranka 0.9.2 under `/usr/local`. [GRAAL HTTPS installer](https://github.com/GRAAL-Lab/graal_utils/blob/main/scripts/install_update_graal_libs_https.sh)

For hardware, use a libfranka release compatible with the Panda firmware. This
driver's build was verified with
[libfranka 0.9.2](https://github.com/frankarobotics/libfranka/releases/tag/0.9.2).
Use the [0.9.2 API headers](https://github.com/frankarobotics/libfranka/tree/0.9.2/include/franka)
and [0.9.2 examples](https://github.com/frankarobotics/libfranka/tree/0.9.2/examples)
as the driver API references.

The driver links `Franka::Franka`. CMake requests a minimum version of 0.9 through
`find_package(Franka 0.9 REQUIRED)`; 0.9.2 is the build-verified baseline.
Other releases, including 0.15.0, have not been verified for this stack.

The upstream [realtime host setup](https://frankarobotics.github.io/docs/doc/libfranka/docs/real_time_kernel.html)
is current Linux kernel and scheduling guidance, independent of the driver API
version. Use it for host configuration; use the release-pinned references above
for libfranka API details.

On Ubuntu 20.04, run from the root of `franka_ctrl_ros2` in a clean Foxy shell:

```bash
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DFER_BUILD_HARDWARE=ON
source install/setup.bash
```

When building from a workspace that also contains the student lesson, pass
`--base-paths src/franka_ctrl_ros2` to build the FER packages on the robot workstation.
The bridge uses the same TCP session and UDP reference protocol on both ROS 2
releases. The student laptop can keep its Jazzy workspace and connect to the
Foxy workstation over those sockets.

On Ubuntu 24.04, run from this repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
```

If you manage libfranka separately, run the installer with `--sim-only`. For a
custom libfranka installation, append
`-DFranka_DIR=/path/to/lib/cmake/Franka` to the CMake arguments.

To build for simulation without libfranka, use `--sim-only` during dependency
installation and select the ROS underlay for your Ubuntu release:

```bash
./scripts/install_dependencies.sh --sim-only
source /opt/ros/foxy/setup.bash  # Use /opt/ros/jazzy/setup.bash on Ubuntu 24.04.
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DFER_BUILD_HARDWARE=OFF
source install/setup.bash
```

The GRAAL controller libraries are required in both builds. Source the installed
workspace in each terminal. Tests are disabled by default. If an existing build
directory has testing enabled, add `-DBUILD_TESTING=OFF` to the CMake arguments
once to update its cached setting.

## Run

Simulation starts both controllers and the simulated driver, initially disabled:

```bash
ros2 launch fer_bringup fer.launch.py
# Add the arm marker view:
ros2 launch fer_bringup fer.launch.py rviz:=true
```

Select controller configurations explicitly:

```bash
ros2 launch fer_bringup fer.launch.py \
  kcl_config:=/absolute/path/kcl_fer.conf \
  dcl_config:=/absolute/path/dcl_fer.conf
```

The same `dcl_config` is passed to the dynamic node and selected backend.
Configuration files are loaded at startup; restart the stack after changing them.

**Hardware**:

Activate FCI and unlock the brakes in Franka Desk before enabling.
`enable` starts torque control; `disable` decelerates the joint reference and
ends the session. These commands do not operate power or brakes.
After `disable`, the controller inhibits motion immediately and enters
`disabling`. Fresh driver feedback confirming `control_active = false` completes
the transition to `disabled`. If confirmation does not arrive within
`disableTimeout` (default 5 seconds in `fer_ctrl/conf/kcl_fer.conf`), it enters `fault`.
`recover` requests `automaticErrorRecovery()` after control has stopped.
Connection failures require restarting the driver. Recovery and reconnection
never resume an old motion.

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
# Hardware:
ros2 launch fer_bringup fer.launch.py isSim:=false robot_ip:=130.251.6.11
# Hardware without the Franka hand:
ros2 launch fer_bringup fer.launch.py isSim:=false robot_ip:=130.251.6.11 with_gripper:=false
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

Use `/fer/srv/control_command` with `fer_msgs/srv/ControlCommand`.
Joint indices are 0..6; joint angles and RPY are radians, distances and gripper
width are metres, and grasp force is newtons. Responses acknowledge acceptance;
observe state and control topics for completion.

```bash
ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand "{command_type: enable}"

ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand \
  "{command_type: move_joint_i_pos, joint_index: 0, joint_setpoint: [0.1], move_type: relative}"

ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand \
  "{command_type: move_cartesian, move_type: relative, frame_type: 1, target_position: [0.0, 0.0, 0.02]}"

ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand "{command_type: stop}"
ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand "{command_type: park}"
ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand "{command_type: unpark}"

ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand \
  "{command_type: gripper_move, gripper_setpoint: 0.04, gripper_speed: 0.05}"

ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand "{command_type: disable}"

# Configured action, ordered priority levels and task names:
ros2 topic echo /fer/ctrl/tpik_action
# Per-task activation functions and reference rates:
ros2 topic echo /fer/tasks/JointsLimit
# Dynamic references and actual commanded torques:
ros2 topic echo /fer/ctrl/dynamic_control
ros2 topic echo /fer/state/state_data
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

## Testing the control chain

Start with simulation before testing hardware. The commands below use the
default `/fer` namespace. A service response reports whether a request was
accepted, not whether the motion completed; check controller state and feedback.

### Simulation smoke test

In each terminal, source ROS and the workspace. The following example isolates
the test from other ROS systems on the network; choose an unused domain ID:

```bash
cd ~/franka_ws
source /opt/ros/foxy/setup.bash  # Use jazzy instead on Ubuntu 24.04.
source install/setup.bash
export ROS_DOMAIN_ID=213
export ROS_LOCALHOST_ONLY=1
```

1. Start the stack in one terminal. Add `rviz:=true` for the arm view.

  ```bash
  ros2 launch fer_bringup fer.launch.py
  ```

2. In separate terminals, monitor feedback and controller state:

  ```bash
  ros2 topic echo /fer/state/state_data --qos-reliability best_effort
  ```

  ```bash
  ros2 topic echo /fer/ctrl/ctrl_data
  ```

  Feedback should update continuously with seven joint positions,
  `connected: true`, `ready: true`, `has_error: false`, and initially
  `control_active: false`. The controller should report `ctrl_state: disabled`.

3. In another terminal, enable control and wait for `ctrl_state: idle` and
  `control_active: true`:

  ```bash
  ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand \
    "{command_type: enable}"
  ```

4. Record the first joint position, then command a relative move of 0.08 rad:

  ```bash
  ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand \
    "{command_type: move_joint_i_pos, joint_index: 0, joint_setpoint: [0.08], move_type: relative}"
  ```

  The controller should enter `move_joints_pos`, then return to `idle`, and
  the first measured joint position should increase by approximately 0.08 rad.
  Check `status` if the move times out or does not reach its target.

5. Optionally, record `tool_pose.position.z`, then move 1 cm along base-frame Z:

  ```bash
  ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand \
    "{command_type: move_cartesian, move_type: relative, frame_type: 1, target_position: [0.0, 0.0, 0.01]}"
  ```

  The controller should enter `move_cartesian`, then return to `idle`, with
  the measured tool Z position approximately 0.01 m higher.

6. Stop any active motion, then disable control:

  ```bash
  ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand "{command_type: stop}"
  ros2 service call /fer/srv/control_command fer_msgs/srv/ControlCommand "{command_type: disable}"
  ```

  Confirm `ctrl_state: disabled` and `control_active: false` before stopping
  the launch with Ctrl-C.

The existing automated integration test covers joint and Cartesian motion,
feedback, state transitions and the TCP bridge. Stop the manual simulation
first, or run the test in a different unused domain:

```bash
ROS_DOMAIN_ID=213 ROS_LOCALHOST_ONLY=1 \
  python3 src/franka_ctrl_ros2/tests/test_simulation.py SimulationTest.test_complete_launch_and_tcp
```

### Real-robot smoke test

Only a trained operator should perform this test, following the robot's safety
procedures. Confirm the emergency stop is accessible and working, the workspace
and entire intended arm path are clear, and the configured tool, payload,
obstacle planes, joint limits and gains are appropriate for the installation.
The configured planes protect the TCP only; they do not provide full-arm
collision checking. The software `stop` and `disable` commands are not
emergency stops.

1. Build with hardware support and verify the host's network, libfranka/firmware
  compatibility and real-time setup as described in Dependencies and build.
  The driver enforces real-time operation by default. In Franka Desk, activate
  FCI and unlock the brakes. Make sure no other controller is commanding the
  robot. Source ROS and the installed workspace in every terminal; use a ROS
  domain shared only by the intended operator and robot nodes.

2. Start the hardware backend, replacing the IP address with the robot's actual
  address. Omit `with_gripper:=false` only if a Franka hand is connected.

  ```bash
  ros2 launch fer_bringup fer.launch.py isSim:=false robot_ip:=YOUR_ROBOT_IP with_gripper:=false
  ```

3. Monitor `/fer/state/state_data` and `/fer/ctrl/ctrl_data` using the commands
  above. Before enabling, verify live joint and tool feedback is plausible,
  `connected: true`, `ready: true`, `has_error: false`,
  `control_active: false`, and `ctrl_state: disabled`. Do not proceed if
  feedback is stale or reports an error.

4. With the operator ready to use the physical emergency stop, send `enable`
  as in the simulation test. Wait for `ctrl_state: idle` and
  `control_active: true`; verify the arm is stable before commanding motion.

5. Select a joint and small relative motion that are safe for the actual pose
  and full arm path. For example, only if joint 0 can safely move +0.08 rad,
  use the joint command from the simulation test. Watch the robot and measured
  position throughout; confirm the target is reached and the state returns to
  `idle`. A different pose may require a different joint or direction.

6. Send `stop` if needed and `disable` when finished. Confirm the arm has
  stopped, `ctrl_state: disabled`, and `control_active: false` before exiting
  the launch. Disable ends torque control but does not apply brakes or turn off
  power; follow the site's shutdown procedure in Franka Desk.

If the driver faults or feedback is lost, stop the test and resolve the cause
before proceeding. `recover` requests error recovery only after control has
stopped; connection failures require restarting the driver. Recovery never
automatically resumes motion.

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

On Foxy, use `ROS_LOCALHOST_ONLY=1` for the two Python integration tests.

Tests exercise task gains, enable flags, conflicting priorities, plane avoidance,
kinematics, state transitions, dynamic control laws, torque/rate limits, reference
shaping, ROS2 launch, TCP/UDP commands, UDP ownership/watchdogs/replay rejection,
and loss of either controller. The UDP socket tests use a fake controller and
exercise network polling with a paused ROS clock.

The simulator uses configurable diagonal joint inertia and viscous damping,
with gravity compensation assumed. It is a control-pipeline test model, without
full Panda dynamics, contacts, collision geometry or grasped objects.
Hardware uses the live libfranka mass, Coriolis, TCP and Jacobian data.
The geometric model and joint limits target Panda; FR3 is not supported by this
configuration. Physical robot operation has not been validated here.
