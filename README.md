# ROS 2 Robot Arm Manipulation with MoveIt2

A ROS 2 (C++) project implementing **6-axis robot arm motion planning and pick-and-place manipulation** using MoveIt2. A modular Commander node exposes the robot's full motion capabilities through ROS 2 topics, enabling external nodes to command the arm with pose goals, joint goals, Cartesian paths, and gripper control.

## Demo

![Pick and Place Demo](demo.gif)



---

## Project Overview

The system implements a complete manipulation pipeline built on MoveIt2 and ros2_control. A **Commander node** wraps the MoveIt2 API and listens for motion commands on ROS 2 topics. A separate **RobotTask node** publishes a pick-and-place sequence, demonstrating autonomous arm coordination with gripper control, Cartesian path execution, and named target homing.

Key behaviors demonstrated:

- 6-DOF motion planning using OMPL (RRTConnect)
- Cartesian path execution for precise vertical approach and retreat
- Gripper open/close coordination with arm motion
- Named target homing (singularity-safe)
- Modular publisher/subscriber architecture — any external node can command the robot

---

## System Architecture

```
RobotTask node
     │
     ├── /pose_command ──────────────────────────────► Commander node
     ├── /open_gripper ──────────────────────────────►      │
     └── /named_target_command ──────────────────────►      │
                                                             │
                                              ┌──────────────┤
                                              ▼              ▼
                                         MoveIt2 (move_group)
                                              │
                                    ┌─────────┴──────────┐
                                    ▼                    ▼
                             arm_controller      gripper_controller
                                    │                    │
                                    └────────┬───────────┘
                                             ▼
                                      ros2_control_node
                                      (mock_components/GenericSystem)
```

### Nodes

| Node | Package | Role |
|---|---|---|
| `my_robot.launch.xml` | `my_robot_bringup` | Starts robot state publisher, ros2_control, MoveIt2, RViz |
| `commander` | `my_robot_commander_cpp` | Translates topic commands into MoveIt2 API calls |
| `robot_task` | `my_robot_commander_cpp` | Publishes the pick-and-place sequence |

### Topics

| Topic | Type | Description |
|---|---|---|
| `/pose_command` | `my_robot_interfaces/PoseCommand` | 6D end-effector pose target |
| `/open_gripper` | `example_interfaces/Bool` | true = open, false = close |
| `/named_target_command` | `example_interfaces/String` | Named pose (e.g. "home", "pose_1") |
| `/joint_command` | `example_interfaces/Float64MultiArray` | 6 joint angles in radians |

### Custom Interfaces

```
PoseCommand.msg
  float64 x
  float64 y
  float64 z
  float64 roll
  float64 pitch
  float64 yaw
  bool cartesian_path
```

---

## Pick-and-Place Sequence

The `robot_task` node executes the following autonomous sequence:

| Step | Action |
|---|---|
| 1 | Open gripper |
| 2 | Move arm to pick location (pose goal) |
| 3 | Descend to object (Cartesian path) |
| 4 | Close gripper |
| 5 | Ascend with object (Cartesian path) |
| 6 | Move arm to place location (pose goal) |
| 7 | Descend to place position (Cartesian path) |
| 8 | Open gripper |
| 9 | Ascend from place position (Cartesian path) |
| 10 | Return to home (named target — singularity-safe) |

---

## Robot Description

The robot is a custom 6-axis serial manipulator with an integrated parallel gripper, built entirely from scratch using URDF/Xacro.

| Joint | Type | Axis | Range |
|---|---|---|---|
| joint1 | revolute | Z | ±180° |
| joint2 | revolute | Y | 0–143° |
| joint3 | revolute | Y | 0–143° |
| joint4 | revolute | Z | ±180° |
| joint5 | revolute | Y | ±90° |
| joint6 | continuous | Z | unlimited |

Gripper: parallel jaw with mirrored prismatic fingers (`mimic` joint), driven by a single `JointTrajectoryController`.

---

## How It Was Built

This section documents the full build process from scratch.

### Robot Description (URDF/Xacro)

The robot was described from scratch using URDF/Xacro across multiple files:

- **`arm.xacro`** — defines 8 links (`base_link`, `shoulder_link`, `arm_link`, `elbow_link`, `forearm_link`, `wrist_link`, `hand_link`, `tool_link`) and 7 joints (6 moving + 1 fixed tool joint). Each link includes both `<visual>` and `<collision>` geometry. All moving joints include explicit `<limit>` tags including `joint6` (continuous type), which is required by `JointTrajectoryController` to avoid a null pointer crash during initialization.

- **`gripper.xacro`** — defines the parallel gripper with a primary prismatic finger joint and a mirrored `<mimic>` joint for the opposite finger. Both fingers are driven by a single controller.

- **`common_properties.xacro`** — shared material definitions (charcoal, ABB orange, light grey, white) referenced across both arm and gripper files.

- **`my_robot.urdf.xacro`** — top-level entry point that includes all xacro files and defines the fixed joint connecting the gripper base to the arm's tool link.

### ros2_control Hardware Interface

A `my_robot.ros2_control.xacro` file was added to declare the ros2_control hardware interface for all 6 arm joints plus the gripper finger joint. This file:

- Uses `mock_components/GenericSystem` as the hardware plugin (simulated hardware — no physical robot required)
- Declares `position` command and state interfaces for each joint
- Sets initial joint positions via a linked `initial_positions.yaml` file

This block is included in `my_robot.urdf.xacro` and is what allows MoveIt2 and ros2_control to communicate with the simulated robot.

### MoveIt2 Configuration (Setup Assistant)

The `my_robot_moveit_config` package was generated using the **MoveIt2 Setup Assistant**, which produced:

- **SRDF** — defines two planning groups (`arm`: joint1–joint6, `gripper`: gripper finger joint), named poses (`home`, `pose_1`, `gripper_open`, `gripper_closed`), and the end effector definition
- **Collision matrix** — auto-generated self-collision checking matrix to speed up planning
- **Kinematics config** — KDL solver assigned to the `arm` planning group
- **Planning pipeline config** — OMPL set as the default planner with RRTConnect as the default algorithm; Pilz, STOMP, and CHOMP also available
- **Controller config** (`moveit_controllers.yaml`) — maps `arm_controller` and `gripper_controller` to `FollowJointTrajectory` action interfaces

### ros2_control Controllers

`ros2_controllers.yaml` (in `my_robot_bringup/config/`) configures the controller manager with three controllers:

- `joint_state_broadcaster` — reads all joint states and publishes to `/joint_states`
- `arm_controller` — `JointTrajectoryController` managing joint1–joint6 with position command/state interfaces
- `gripper_controller` — `JointTrajectoryController` managing the gripper finger joint

### Bringup Package

`my_robot_bringup` provides the main launch file (`my_robot.launch.xml`) which wires everything together:

- Runs `robot_state_publisher` with the xacro-processed URDF
- Starts `ros2_control_node` with the controllers config
- Spawns all three controllers via individual `spawner` nodes
- Includes `move_group.launch.py` from `my_robot_moveit_config`
- Launches RViz2 with a pre-configured MoveIt2 display

### Custom Interfaces

A `my_robot_interfaces` package was created with a single custom message:

```
PoseCommand.msg
  float64 x
  float64 y
  float64 z
  float64 roll
  float64 pitch
  float64 yaw
  bool cartesian_path
```

This allows external nodes to send full 6D pose commands including whether to use a direct motion plan or a Cartesian path.

### Commander Node (C++)

The `Commander` class (`commander_template.cpp`) wraps the MoveIt2 `MoveGroupInterface` API and exposes robot control through four ROS 2 topic subscribers:

| Method | Triggered by | What it does |
|---|---|---|
| `goToPoseTarget()` | `/pose_command` | Plans and executes a 6D end-effector pose goal, optionally via Cartesian path |
| `goToJointTarget()` | `/joint_command` | Plans and executes a joint-space goal |
| `goToNamedTarget()` | `/named_target_command` | Executes a pre-saved named pose directly from joint angles (IK-free) |
| `openGripper()` / `closeGripper()` | `/open_gripper` | Moves gripper to named open/closed position |

A private `planAndExecute()` helper handles the plan → check success → execute pattern consistently across all motion types.

### RobotTask Publisher Node (C++)

`robot_task.cpp` is a separate publisher node that sends the full pick-and-place command sequence to the Commander via topics. It uses a one-shot timer (2-second startup delay) to ensure the Commander is ready before publishing, and `std::this_thread::sleep_for()` delays between commands to allow each motion to complete before the next command is sent.

Named target homing (`sendNamedTarget("home")`) is used for the final step instead of a pose goal, because the home position sits on a kinematic singularity (directly above the robot base) where the IK solver cannot find a unique solution.

### Notable Engineering Challenges

- **`joint6` missing `<limit>` tag** — `JointTrajectoryController::on_init()` crashes with a null pointer dereference when any joint in the controller's joint list has no velocity limit defined. Continuous joints do not require position limits but still need `effort` and `velocity` values in the `<limit>` tag. This is a non-obvious URDF requirement not enforced by the URDF parser itself.

- **Kinematic singularity at home position** — attempting to command the arm to (0, 0, 0.8) via pose goal fails because that position is directly above the base rotation axis, making joint1 indeterminate. Solved by using a named target instead of a pose goal for homing.

---

## Packages

| Package | Language | Purpose |
|---|---|---|
| `my_robot_description` | URDF/Xacro | Robot geometry, collision, materials, ros2_control hardware interface |
| `my_robot_moveit_config` | YAML/Python | MoveIt2 configuration — SRDF, kinematics, planning pipelines, controllers |
| `my_robot_bringup` | XML/YAML | Launch file, ros2_controllers config |
| `my_robot_commander_cpp` | C++ | Commander node + RobotTask publisher node |
| `my_robot_interfaces` | ROS 2 interfaces | Custom `PoseCommand.msg` |

---

## Prerequisites

- Ubuntu 24.04
- ROS 2 Jazzy
- MoveIt2 (`ros-jazzy-moveit`)
- ros2_control (`ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers`)

## Installation

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/frankNumfor/ros2-moveit2-robot-arm.git

cd ~/ros2_ws
colcon build
source install/setup.bash
```

## Usage

```bash
# Terminal 1 — launch robot, controllers, MoveIt2, RViz
ros2 launch my_robot_bringup my_robot.launch.xml

# Terminal 2 — start Commander node
ros2 run my_robot_commander_cpp commander

# Terminal 3 — run pick-and-place task
ros2 run my_robot_commander_cpp robot_task
```

### Send commands manually

```bash
# Move arm to a pose
ros2 topic pub -1 /pose_command my_robot_interfaces/msg/PoseCommand \
  "{x: 0.7, y: 0.0, z: 0.4, roll: 3.14, pitch: 0.0, yaw: 0.0, cartesian_path: false}"

# Open gripper
ros2 topic pub -1 /open_gripper example_interfaces/msg/Bool "{data: true}"

# Go to named pose
ros2 topic pub -1 /named_target_command example_interfaces/msg/String "{data: home}"

# Send joint angles
ros2 topic pub -1 /joint_command example_interfaces/msg/Float64MultiArray \
  "{data: [1.5, 0.5, 0.0, 1.5, 0.0, -0.7]}"
```

---

## Skills & Technologies

`ROS 2 Jazzy` `MoveIt2` `ros2_control` `C++` `URDF/Xacro` `Motion Planning` `OMPL` `Cartesian Path Planning` `Inverse Kinematics` `Pick and Place` `Custom Interfaces` `Ubuntu 24.04`
