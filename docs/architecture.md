# FER control architecture

The implementation follows a command/state/task organization ROS2 package and node layout.

## Components

| Role | Implementation |
| --- | --- |
| Kinematic ROS node | `fer::KinematicController` |
| Command/state/task core | `fer::TaskPriorityController`, `fsm::FSM` |
| Task and action solver | IKCL tasks, `tpik::ActionManager`, `tpik::iCAT`, `tpik::Solver` |
| Kinematic configuration | `fer_ctrl/conf/kcl_fer.conf` |
| ROS dynamic reference generator | `fer::DynamicControlNode`, `JointReferenceGenerator` |
| Realtime dynamic control law | `fer::DynamicController` |
| Dynamic configuration | `fer_ctrl/conf/dcl_fer.conf` |
| Hardware backend | `fer::FrankaDriver`, `franka::Robot`, `franka::Model` |
| Simulation backend | `fer::Simulator`, same dynamic-controller library |
| Robot model | `fer::FrankaArmModel : rml::ArmModel` shared by every backend |

```mermaid
flowchart LR
  operator[ROS2 client or TCP bridge] -->|ControlCommand| kcl[KinematicController: commands / FSM / TPIK]
  kcl -->|ControlData: desired joint velocities| dcl[DynamicControlNode: bounded joint references]
  dcl -->|DynamicControlData: position / velocity / acceleration| backend[Driver or simulator]
  backend --> dynamics[DynamicController: computed torque or joint impedance]
  dynamics -->|Torques| robot[FCI or simulated joint plant]
  robot -->|Joints / TCP / Jacobian / model / health| kcl
  robot -->|Feedback| dcl
  kcl -->|Enable / disable / recover| backend
```

## Task-priority configuration

`kcl_fer.conf` retains the reference file's `tasks`, `priorityLevels`,
`actions`, and `states` sections. Tasks are constructed in `CreateTasks()`,
configured by `ConfigureTasksFromFile()`, grouped by
`ConfigurePriorityLevelsFromFile()`, and selected through
`ConfigureActionsFromFile()`.

The registered tasks are:

| Task | Role |
| --- | --- |
| `JointsLimit` | Seven-joint inequality task with configurable activation intervals |
| `ObstacleAvoidance` | Signed distances from the TCP to configured planes |
| `JointsPosition` | Joint position tracking |
| `JointsVelocity` | Joint velocity tracking |
| `ToolCartesianDistance` | Cartesian translation |
| `ToolCartesianOrientation` | Cartesian orientation |
| `JointsPosture` | Lower-priority redundant posture, using `unparkedJointsPos` |

The file order of `priorityLevels` defines TPIK's unified priority order.
An action lists its participating levels in that order. Levels can combine
multiple tasks. The default motion actions place joint limits and plane
avoidance above the motion objective; `MoveTool` also includes a posture level.

The configuration loader rejects missing or unknown tasks, bad vector lengths,
duplicate levels/actions, unknown references and inconsistent action ordering.
New task classes are registered in `CreateTasks()`; changing their gains,
enable flags, saturations, priority grouping or action membership is done in
the configuration file.

Plane normals point toward the allowed half-space:
`normal.dot(toolPosition) + offset >= clearance`. The default plane is the
table at base-frame z=0.10 m. Activation bounds contain one value per plane.
The plane task uses signed distance and its matching Jacobian so it also points
toward the safe side on or below the plane. This is TCP plane avoidance; it does
not provide full-arm collision checking or path planning.

The installed IKCL version's `JointsLimit` loader omits its inherited enable
flag. A small derived task applies that flag after the standard IKCL
configuration. The source libraries are not modified.

The shared RML Panda model is checked against reference forward kinematics.
The RML tool attachment combines the fixed 0.107 m joint-7-to-flange
transform with the driver's `F_T_EE`. Panda feedback can contain rounded
rotation entries such as `0.7071`. The kinematic controller uses the nearest
orthogonal matrix for the flange rotation only if it preserves handedness
and changes each entry by at most `1e-5`. It keeps the measured translation.
ROS pose conversion normalizes quaternions within `1e-5` of unit length.
Incoming poses outside that tolerance fail validation.

## Commands and states

Each command and state has a header and implementation file under
`fer_ctrl/{include,src}/fer_ctrl/{commands,states}`. Commands validate goals
before changing `RobotInfo`. The FSM controls allowed commands and transitions;
states select configured actions and update task references.

The control timer follows the order: `SwitchState`, `ProcessEventQueue`,
then `ExecuteState`, followed by task updates and the solver. Accepted commands
schedule transitions for the next timer call. Transitions requested by a state's
`Execute` method take effect on the following call. Driver faults and feedback
failures still stop control immediately.

Idle accepts all commands subject to feedback and driver checks. Joint-position,
joint-velocity and Cartesian motion states accept replacement motion commands
and park. Parking and unparking accept stop, disable and Franka recovery only;
motion commands are rejected. Unpark is allowed from idle or parked.
`isSim=true` additionally permits joint-position commands
from parked. Bringup passes its global `isSim` argument to the controllers;
standalone `control.launch.py` defaults it to false. Self-transitions are not registered;
updating a goal in the current motion state does not run its entry hook again.

```mermaid
stateDiagram-v2
  [*] --> disabled
  disabled --> idle: enable during user stop
  idle --> enabling: motion permission restored
  parked --> enabling: motion permission restored
  enabling --> parked: driver acknowledges parked hold
  disabled --> enabling: enable with fresh ready feedback
  enabling --> idle: driver acknowledges torque control
  enabling --> fault: timeout or error
  enabling --> disabling: disable
  idle --> disabling: disable
  disabling --> disabled: fresh feedback confirms control stopped
  disabling --> fault: disableTimeout or driver request failure
  idle --> move_joints_pos: joint position
  idle --> move_joints_vel: joint velocity
  idle --> move_cartesian: Cartesian goal
  idle --> parking: park
  parking --> parked: goal reached
  parked --> unparking: unpark
  unparking --> idle: goal reached
  move_joints_pos --> idle: reached / stop / user stop / timeout
  move_joints_vel --> idle: stop / user stop / command expired
  move_cartesian --> idle: reached / stop / user stop / timeout
  fault --> disabled: explicit recover after the driver stops
```

The kinematic controller's `control_enabled` records software enable.
The driver's `control_active` reports a running torque session. With fresh
connected feedback in mode 5 (user stop), no error, `ready=false` and
`control_active=false`, an enable request goes directly to `idle`.
A switch release cancels queued and active arm goals. The controller stays
enabled and returns to `idle` unless the arm was already parked. The dynamic
node inhibits its output and resets references to measured joint positions.

On a fresh transition to mode 1 (idle) with `ready=true`, the enabled
controller enters `enabling`, requests driver control once and starts
`enableTimeout`. The driver requires a fresh hold reference received after
the request, with zero velocity and acceleration. An interrupted move needs
a new command. Disable, faults and feedback loss prevent automatic restart.

Disable and stop remain available when feedback is stale. Stop preserves the
parked state and cancels a pending enable. Idle and parked request zero velocity.
Disable enters `disabling` immediately from any state, clears velocity goals and
sets `control_enabled` false. While disabling, motion, enable and recovery are
rejected; stop and repeated disable requests preserve the stop deadline.
Only fresh, connected feedback received since entry with `control_active` false
confirms completion. Missing stop confirmation faults after `disableTimeout`
(default 5 seconds); feedback loss also enters this stopping phase.
A rejected motion request leaves the active goal unchanged. Restored feedback
or recovery does not re-enable control.

The TCP bridge reports `disabling` as `DISABLING` (code 10), appended after
`ENABLING` to preserve existing status codes.

Cartesian RPY uses `Rz(yaw) Ry(pitch) Rx(roll)`. Absolute poses use BASE.
Relative BASE requests add translation in base coordinates and premultiply the
current rotation; relative EE requests postmultiply the current tool transform.
Joint requests use indices 0..6 and SI units.

## Dynamic controller

The ROS dynamic node generates bounded position, velocity and acceleration
references from KCL velocities. It applies acceleration/jerk limits and limits
integrated position error relative to measured joints. It resets the reference
while disabled or waiting for the driver's acknowledgement.

The actual torque law runs with current state and model data in the driver's
libfranka callback. With position error `e = q_ref - q` and velocity error
`de = dq_ref - dq`:

```text
ComputedTorque:
    tau = M(q) * (ddq_ref + Kp * e + Kd * de) + coriolis(q, dq)

JointImpedance:
    tau = Kp * e + Kd * de + coriolis(q, dq)
```

The controller checks finite data and positive-definite inertia, bounds position
error, and applies per-joint torque and torque-rate limits. Gravity is excluded
from the commanded torque because FCI compensates it internally. The reference
generator and dynamic control law share `dcl_fer.conf`; top-level launch passes
the same file to the dynamic node and backend.

The [official libfranka 0.9.2 impedance example](https://github.com/frankarobotics/libfranka/blob/0.9.2/examples/joint_impedance_control.cpp)
illustrates the torque/Coriolis convention and realtime callback use. This link
is pinned to the release used to verify the driver's build.

## Realtime boundary and watchdogs

One worker owns all `franka::Robot` and `franka::Model` operations.
ROS callbacks only transfer fixed-size references and service intent.
Two single-producer/single-consumer triple buffers exchange commands and
feedback without blocking.

`ComputeTorqueCommand()` reads current joints, mass, Coriolis and Jacobian, computes
torques, and returns `franka::Torques` at 1 kHz. The callback has no ROS
publications, logging or mutex acquisition; the dynamic law uses fixed-size
Eigen matrices. The driver enables libfranka's rate limiting and 100 Hz filter.

On disable, shutdown, or stale dynamic references, the worker latches stopping
and generates a local deceleration reference. It waits for the reference and
measured velocity to settle before returning `MotionFinished`. Invalid model
data and stop timeouts end the session and latch an error. The driver recognizes
the specific libfranka 0.9.2 user-stop abort as the end of a torque session.
Other control exceptions and watchdog errors still require explicit recovery.

Each stage has a watchdog using its operating clock:

1. KCL disables on missing robot feedback.
2. DCL disables on stale KCL commands or feedback.
3. The driver stops on stale DCL references.

Only newly received feedback snapshots are published. Simulation controllers
use the shared ROS `/clock`; TPIK receives that time explicitly in milliseconds.
Hardware driver watchdogs use steady wall time, while TPIK uses its realtime
clock when `isSim=false`. Unit tests supply deterministic time with `isSim=true`.
The driver does not change collision thresholds, payload or end-effector settings.
Connection loss requires restarting the driver.

The gripper uses an independent libfranka connection and multithreaded executor,
so stop can interrupt a blocking move or grasp. Its ROS operations do not enter
the arm's realtime callback.

## ROS interfaces

All names below are relative to the namespace, normally `/fer`:

| Name | Type | Purpose |
| --- | --- | --- |
| `srv/control_command` | `fer_msgs/srv/ControlCommand` | Operator commands |
| `driver/command` | `fer_msgs/srv/DriverCommand` | Arm enable/disable/recovery |
| `gripper/command` | `fer_msgs/srv/DriverCommand` | Gripper operations |
| `ctrl/ctrl_data` | `fer_msgs/msg/ControlData` | KCL state and velocities |
| `ctrl/dynamic_control` | `fer_msgs/msg/DynamicControlData` | DCL joint references |
| `ctrl/tpik_action` | `fer_msgs/msg/TPIKAction` | Current action and ordered levels/tasks |
| `tasks/<task name>` | `fer_msgs/msg/TaskStatus` | Task enable, membership, activations and reference rate |
| `ctrl/task_status` | `fer_msgs/msg/TaskStatus` | Motion-error summary |
| `state/state_data` | `fer_msgs/msg/StateData` | Joints, TCP, Jacobian, dynamics, torques and health |
| `joint_states` | `sensor_msgs/msg/JointState` | Standard arm feedback |
| `gripper/state` | `fer_msgs/msg/GripperState` | Gripper measurement and operation status |
| `visualization/arm` | `visualization_msgs/msg/Marker` | Simplified arm geometry |
| `visualization/joint_markers` | `visualization_msgs/msg/MarkerArray` | Arm, joints, base and configured avoidance planes |
| `tool_control/update`, `tool_control/feedback` | Interactive-marker messages | RViz tool pose preview and drag/release events |
| `tool_control/get_interactive_markers` | `visualization_msgs/srv/GetInteractiveMarkers` | Initial interactive marker and controls |
| `/tf` | `tf2_msgs/msg/TFMessage` | Measured tool, joint frames, interactive preview and Cartesian goal |

Feedback uses sensor-data QoS with depth one; references use reliable QoS with
depth one. Services report acceptance, with completion observed through state.
KCL forwards driver requests asynchronously.

`RobotVisualizer` separates configuration and ROS initialization from its
periodic `Run`, `ProcessToolCommand` and `PublishMarkers` functions.
`CreateToolControlMarker` builds the controls and `HandleToolControlFeedback`
handles drag events.
Pose updates publish the `ctrl_frame` preview; mouse release queues a Cartesian
service request. No commands are sent while dragging. Joint-frame TFs form a
serial chain from the base through joints 1 to 7, using RML parent-to-child
transforms. Display geometry stays in the base frame, and the measured tool
transform comes from feedback. Plane markers
use the same normal/offset geometry as the selected KCL configuration.

`FrankaTCPBridge` contains an `ArmCommandParser`, a 100 Hz wall timer for TCP
commands, a 100 Hz ROS-clock feedback timer, and a configurable wall timer for
UDP references (250 Hz by default). It buffers incomplete TCP frames and partial writes, bounds
pending service requests and output queues, and accepts reconnections. The
packed `ArmProtocol` header uses command IDs and payload framing;
FER joint arrays contain exactly seven entries. Reports stream asynchronously
from ROS feedback. The parser translates binary commands into the same ROS2
service used by ROS2 clients and RViz. `dummy_client_node` monitors this protocol
and can send stop explicitly.

Header-only TCP commands enable or disable UDP reference ownership. Enable
requires fresh enabled idle control and returns a new session token over TCP.
`UdpReferenceSession` validates exact datagram sizes, finite joint/Cartesian
references and strictly increasing sequence numbers. The bridge pins the first
valid sender, coalesces references, and sends at most one reference service
request at a time through the same ROS client as TCP commands. TCP feedback and
gripper commands continue while TCP arm motion is rejected. Revocation clears
unsent references and queues stop after previously issued references; outstanding
requests fence the next session. The steady-clock UDP watchdog, TCP disconnect,
reference rejection, and lost/inactive/faulted feedback revoke ownership. Socket
polling and this watchdog continue while ROS time is paused. See the README for
the wire layout and the two-process Python example.

Namespaces separate ROS names. Multiple arms also require distinct base/tool
frame IDs and matching frame parameters across their nodes.

## Simulator

The simulator consumes the same DCL reference messages and evaluates the same
dynamic law. Its plant uses configurable diagonal joint inertia and viscous
damping, with gravity compensation assumed. This validates torque tracking and
watchdogs without hardware. It does not reproduce full Panda dynamics,
contacts, collision geometry, or grasped objects.

The simulator owns the global ROS `/clock`. Its wall-timer period is
`1 / (loop_rate * simTimeScale)`, while each tick advances `1 / loop_rate`
simulated seconds. Physics substeps remain at most 1 ms. Controller timers,
action transitions, gripper motion, watchdogs and timestamps follow the same
simulated timeline.
