# barrett-ros2-pkg
> Native ROS 2 packages for the Barrett WAM arm, BarrettHand, Force/Torque Sensor, and Perception Palm.

**Current CI Status**: [![Build Status](https://git.barrett.com/software/barrett-ros2-pkg/badges/devel/build.svg)](https://git.barrett.com/software/barrett-ros2-pkg/pipelines)

<!-- TOC -->

- [Overview](#overview)
- [Architecture & Conversion Status](#architecture--conversion-status)
- [Prerequisites](#prerequisites)
- [Installation](#installation)
- [Running the WAM Node (hardware)](#running-the-wam-node-hardware)
- [Running the WAM Simulation](#running-the-wam-simulation)
  - [Visualization sim](#visualization-sim-wam_empty_sim)
  - [Full sim with ros2_control](#full-sim-with-ros2_control-wam_sim)
  - [Standalone BarrettHand](#standalone-barretthand)
- [Running the Perception Palm](#running-the-perception-palm)
  - [Set up cameras](#set-up-cameras)
  - [Calibration](#calibration)
  - [Running the demo](#running-the-demo)
- [Running WAM Demos (Teach & Play)](#running-wam-demos-teach--play)
- [Subscribed Topics](#subscribed-topics)
- [Published Topics](#published-topics)
- [Services](#services)
- [Directory Structure](#directory-structure)
- [Contributing](#contributing)
- [Resources](#resources)

<!-- /TOC -->

## Overview

This repository provides ROS 2 packages for Barrett Technology hardware:

| Package | Type | Description |
| --- | --- | --- |
| `wam_node` | ROS 2 (C++) | Native [libbarrett](https://git.barrett.com/software/libbarrett) wrapper that controls the WAM arm, BarrettHand, and Force/Torque Sensor (FTS) hardware. Also hosts the Perception Palm launch files. |
| `wam_sim` | ROS 2 (launch/assets) | RViz visualization and an optional `ros2_control` mock-hardware simulation of the WAM/BarrettHand. |
| `wam_demos` | ROS 2 (C++) | Teach-and-play demo: records and replays trajectories via CSV files. Works against `wam_node` or `wam_sim`. |
| `wam_msgs`, `wam_srvs` | ROS 2 (interfaces) | Message and service definitions for the WAM. |
| `bhand_msgs`, `bhand_srvs` | ROS 2 (interfaces) | Message and service definitions for the BarrettHand. |
| `src/` (`perception_palm`, `wam_sim_node`, `wam_moveit_config`, `wam_description`, …) | ROS 1 (legacy) | Original ROS 1 packages retained for reference and porting. Not built by the ROS 2 build. |

## Architecture & Conversion Status

This package is **native ROS 2** — there is **no `ros1_bridge` and no `roscore`** in the runtime path. The table below tracks what has been converted:

| Component | Status | Notes |
| --- | --- | --- |
| `wam_node` (WAM / BarrettHand / FTS) | ✅ Native ROS 2 | Auto-detects the connected hardware from the CAN bus. |
| `wam_node.launch.py` | ✅ Native ROS 2 | Runs the node with terminal stdin attached for libbarrett's zeroing prompt. |
| `wam_empty_sim.launch.py` | ✅ Native ROS 2 | `robot_state_publisher` + `joint_state_publisher` + `rviz2`. |
| `wam_sim.launch.py` | ✅ Native ROS 2 | GUI-jog visualization, or a `ros2_control` mock-hardware stack (`use_ros2_control:=true`). Replaces the old ROS 1 sim + MoveIt path. |
| `perception_palm_mono/stereo.launch.py` | ⚠️ Partial | Camera (`usb_cam`) + `rviz2` + static TF are native. The IR/LED/laser driver (`perception_palm_node`) is **not yet ported** — see below. |
| `perception_palm_node` (`palm_mcp.cpp`) | ❌ ROS 1 only | roscpp + MCP2210 USB-HID driver. Needs an rclcpp port before the IR range, LED, and laser services work natively. |
| Full physics sim + MoveIt | ❌ ROS 1 only | `wam_sim_node`, `bhand_sim_node`, and `wam_moveit_config` remain ROS 1. A native replacement would use MoveIt 2 + `ros2_control`. |

## Prerequisites

- **Ubuntu 22.04** with **ROS 2 Humble**, or **Ubuntu 24.04** with **ROS 2 Jazzy**. Install ROS 2 from the [official docs](https://docs.ros.org/en/humble/Installation.html). `ros-<distro>-desktop` is recommended (it includes RViz).
- **[Libbarrett 3.0](https://git.barrett.com/software/libbarrett)** — the real-time C++ controls library that drives the WAM. Required to build and run `wam_node`.
- **colcon** build tooling:
  ```sh
  sudo apt install python3-colcon-common-extensions
  ```
- Runtime packages used by the launch files (substitute your distro, e.g. `humble` or `jazzy`):
  ```sh
  sudo apt install \
    ros-$ROS_DISTRO-robot-state-publisher \
    ros-$ROS_DISTRO-joint-state-publisher \
    ros-$ROS_DISTRO-joint-state-publisher-gui \
    ros-$ROS_DISTRO-rviz2 \
    ros-$ROS_DISTRO-ros2-control \
    ros-$ROS_DISTRO-ros2-controllers \
    ros-$ROS_DISTRO-usb-cam
  ```
- `libudev` (for hardware access):
  ```sh
  sudo apt install libudev-dev
  ```

> **Note:** The legacy `sourceROS1.sh` / `buildROS1.sh` scripts and the ROS 1 packages under `src/` are **not** needed for the native ROS 2 workflow. They are kept only for reference and future porting.

## Installation

Clone the repository:
```sh
cd ~
git clone https://git.barrett.com/software/barrett-ros2-pkg.git
cd ~/barrett-ros2-pkg
```

Build all ROS 2 packages (this builds the interface packages first, then the nodes):
```sh
source /opt/ros/$ROS_DISTRO/setup.bash
./build.sh
```

Source the workspace before running anything. `source.sh` sources your ROS 2 distro and every package's install space:
```sh
source ~/barrett-ros2-pkg/source.sh
```
> If your ROS 2 distro is not the one hard-coded at the top of `source.sh`, edit the first `source /opt/ros/<distro>/setup.bash` line to match.

You can add the source step to your shell startup:
```sh
echo 'source ~/barrett-ros2-pkg/source.sh' >> ~/.bashrc
```

## Running the WAM Node (hardware)

Connect the **WAM arm, BarrettHand, and/or Force/Torque Sensor** over the CAN bus, then:
```sh
source ~/barrett-ros2-pkg/source.sh
ros2 launch wam_node wam_node.launch.py
```

The node **auto-detects** the connected hardware — the WAM's degrees of freedom (3/4/7), and whether a BarrettHand or FTS is present. If the WAM needs zeroing, libbarrett prompts you on the terminal to move the arm to its home position and press **Enter** (this is why the launch runs the node with the terminal attached).

The launch file also accepts `dof:=`, `bhand:=`, `fts:=`, `mono_camera:=`, and `stereo_camera:=` arguments for parity with the simulation, but on real hardware they are informational only — the actual configuration comes from what is detected on the CAN bus:
```sh
ros2 launch wam_node wam_node.launch.py dof:=4 bhand:=false fts:=false mono_camera:=false stereo_camera:=false
```

## Running the WAM Simulation

The simulation is purely native ROS 2 — no hardware, `roscore`, or bridge required. Two launch files are provided.

### Visualization sim (`wam_empty_sim`)

Shows the robot model in RViz with default joint states. Useful as a lightweight viewer, including alongside `wam_node` on real hardware.
```sh
source ~/barrett-ros2-pkg/source.sh
ros2 launch wam_sim wam_empty_sim.launch.py dof:=<4|7> bhand:=<true|false> fts:=<true|false>
```

### Full sim with `ros2_control` (`wam_sim`)

By default this launches `robot_state_publisher` + **`joint_state_publisher_gui`** + `rviz2`, so you can jog the joints with the GUI sliders:
```sh
ros2 launch wam_sim wam_sim.launch.py dof:=<4|7> bhand:=<true|false> fts:=<true|false>
```

Pass `use_ros2_control:=true` to instead run a **`ros2_control` mock-hardware stack** (`controller_manager` + `joint_state_broadcaster` + `joint_trajectory_controller`). The `<ros2_control>` interfaces are generated automatically from the selected URDF's movable joints:
```sh
ros2 launch wam_sim wam_sim.launch.py dof:=7 bhand:=true use_ros2_control:=true
```
Command the arm by publishing to `/joint_trajectory_controller/joint_trajectory`, or use `rqt_joint_trajectory_controller`.

> **Note:** `joint_state_publisher_gui` and `ros2_control`'s `joint_state_broadcaster` both publish `/joint_states`, so they are **mutually exclusive** — `use_ros2_control` selects which one drives the robot.

### Standalone BarrettHand

Visualize the BarrettHand on its own with `dof:=0 bhand:=true`:
```sh
ros2 launch wam_sim wam_sim.launch.py dof:=0 bhand:=true          # GUI jog
ros2 launch wam_sim wam_empty_sim.launch.py dof:=0 bhand:=true    # static view
```

## Running the Perception Palm

The camera streaming and visualization are native ROS 2. The IR range-finder, LED, and laser depend on `perception_palm_node`, which has **not yet been ported** from ROS 1 (see [Conversion Status](#architecture--conversion-status)); until then those features are unavailable natively.

### Set up cameras

1. **Connect the Perception Palm to the PC.**
2. Identify the camera device nodes:
   ```sh
   ls /dev/video*
   ```
   To confirm which device is which, use a viewer such as `guvcview`:
   ```sh
   sudo apt install guvcview
   guvcview -d /dev/video0
   ```
   The defaults are `/dev/video0` (left) and `/dev/video2` (right). Override them with launch arguments (see below) — no need to edit the launch files.
3. Load the correct camera module (every time you plug in the palm or reboot). For **one** camera:
   ```sh
   sudo rmmod uvcvideo && sudo modprobe uvcvideo
   ```
   For **two** cameras:
   ```sh
   sudo rmmod uvcvideo && sudo modprobe uvcvideo quirks=128
   ```

> Two cameras run simultaneously at up to 320×240; a single camera runs at up to 1600×1200. The camera with the red filter is mounted rotated 180°.

### Calibration

**IR Range finder** *(requires the pending native port to use through ROS 2)* — the underlying calibration utility still runs standalone:
```sh
cd ~/barrett-ros2-pkg/src/perception_palm/include/MCP2210-Library
make
sudo ./dist/Debug/GNU-Linux-x86/ir_calibrate
```
Follow the on-screen instructions.

**Cameras** — optional. See the ROS [Stereo](http://wiki.ros.org/camera_calibration/Tutorials/StereoCalibration) / [Monocular](http://wiki.ros.org/camera_calibration/Tutorials/MonocularCalibration) calibration tutorials.

### Running the demo

Configure the camera module as in [Set up cameras](#set-up-cameras), then launch. For **one** camera:
```sh
source ~/barrett-ros2-pkg/source.sh
ros2 launch wam_node perception_palm_mono.launch.py
# override the device if needed:
ros2 launch wam_node perception_palm_mono.launch.py video_device:=/dev/video0
```
For **two** cameras:
```sh
source ~/barrett-ros2-pkg/source.sh
ros2 launch wam_node perception_palm_stereo.launch.py
# override devices if needed:
ros2 launch wam_node perception_palm_stereo.launch.py left_device:=/dev/video0 right_device:=/dev/video2
```
Press **Ctrl-C** to quit.

**Troubleshooting:** if a camera node fails to start, re-check that the `uvcvideo` module configuration (one vs. two cameras) matches your launch, and that the `*_device` arguments point at the right `/dev/video*` nodes.

## Running WAM Demos (Teach & Play)

Start `wam_node` or `wam_sim` first (see above). In a new sourced terminal:

**Teach** — record a trajectory to a CSV file:
```sh
source ~/barrett-ros2-pkg/source.sh
ros2 run wam_demos teach -n <name> -t <record-type>
```
`-n <name>` (optional) names the saved CSV. `-t <record-type>` (optional) selects what is recorded:
- **jp** — joint positions
- **jv** — joint velocities
- **tp** — tool poses
- **tv** — tool velocities

**Play** — replay a recorded trajectory:
```sh
source ~/barrett-ros2-pkg/source.sh
ros2 run wam_demos play <name>
```

## Subscribed Topics

Run `wam_node` or `wam_sim`, then `ros2 topic list` to see everything live.

### WAM subscribed topics
| Topic | Type | Description |
| --- | --- | --- |
| `/wam/RTJointPositionCMD` | [`wam_msgs/RTJointPositions`](wam_msgs/msg/RTJointPositions.msg) | Continuous joint position commands. |
| `/wam/RTJointVelocityCMD` | [`wam_msgs/RTJointVelocities`](wam_msgs/msg/RTJointVelocities.msg) | Continuous joint velocity commands. |
| `/wam/RTCartPositionCMD` | [`wam_msgs/RTCartPosition`](wam_msgs/msg/RTCartPosition.msg) | Continuous end-effector Cartesian position commands. |
| `/wam/RTCartPoseCMD` | [`wam_msgs/RTCartPose`](wam_msgs/msg/RTCartPose.msg) | Continuous end-effector Cartesian pose commands. |
| `/wam/RTCartOrientationCMD` | [`wam_msgs/RTCartOrientation`](wam_msgs/msg/RTCartOrientation.msg) | Continuous end-effector orientation commands. |
| `/wam/RTLinearVelocityCMD` | [`wam_msgs/RTLinearVelocity`](wam_msgs/msg/RTLinearVelocity.msg) | Continuous end-effector linear velocity commands. |
| `/wam/RTAngularVelocityCMD` | [`wam_msgs/RTAngularVelocity`](wam_msgs/msg/RTAngularVelocity.msg) | Continuous end-effector angular velocity commands. |
| `/wam/RTLinearandAngularVelocityCMD` | [`wam_msgs/RTLinearandAngularVelocity`](wam_msgs/msg/RTLinearandAngularVelocity.msg) | Continuous end-effector linear + angular velocity commands. |

## Published Topics

### WAM published topics
| Topic | Type | Description |
| --- | --- | --- |
| `/wam/ToolPose` | `geometry_msgs/PoseStamped` | Current end-effector pose. |
| `/joint_states` | `sensor_msgs/JointState` | Current joint positions of the WAM and/or BarrettHand. |
| `/wam/jointVelocity` | `sensor_msgs/JointState` | Current joint velocities. |
| `/wam/toolVelocity` | `geometry_msgs/Twist` | Current tool velocity. |

### FTS published topics
| Topic | Type | Description |
| --- | --- | --- |
| `/FTS/States` | `geometry_msgs/Wrench` | Force/Torque sensor data. |

### BarrettHand published topics
| Topic | Type | Description |
| --- | --- | --- |
| `/bhand/TactileStates` | [`bhand_msgs/TactileStateArray`](bhand_msgs/msg/TactileStateArray.msg) | Tactile sensor data. |
| `/bhand/FingertipTorques` | [`bhand_msgs/FingerTipTorques`](bhand_msgs/msg/FingerTipTorques.msg) | Fingertip torque sensor data. |

### Perception Palm published topics
*(Available once `perception_palm_node` is ported; camera topics are available now via `usb_cam`.)*
| Topic | Type | Description |
| --- | --- | --- |
| `/perception_palm/ir/range` | `sensor_msgs/Range` | IR range (0.025 m–0.5 m). *Pending native port.* |
| `/perception_palm/image_raw` | `sensor_msgs/Image` | Mono camera image (1600×1200 @ 30 FPS). |
| `/perception_palm/left/image_raw` | `sensor_msgs/Image` | Left stereo image (320×240 @ 30 FPS, red filter, rotated 180°). |
| `/perception_palm/right/image_raw` | `sensor_msgs/Image` | Right stereo image (320×240 @ 30 FPS). |

## Services

Run `wam_node` or `wam_sim`, then `ros2 service list` to see everything live.

### WAM services
| Service | Type | Example |
| --- | --- | --- |
| `/wam/idle` | `std_srvs/Trigger` | `ros2 service call /wam/idle std_srvs/srv/Trigger` |
| `/wam/moveHome` | `std_srvs/Trigger` | `ros2 service call /wam/moveHome std_srvs/srv/Trigger` |
| `/wam/holdCartPosition` | `std_srvs/SetBool` | `ros2 service call /wam/holdCartPosition std_srvs/srv/SetBool "data: true"` |
| `/wam/holdJointPosition` | `std_srvs/SetBool` | `ros2 service call /wam/holdJointPosition std_srvs/srv/SetBool "data: true"` |
| `/wam/holdCartOrientation` | `std_srvs/SetBool` | `ros2 service call /wam/holdCartOrientation std_srvs/srv/SetBool "data: true"` |
| `/wam/holdCartPose` | `std_srvs/SetBool` | `ros2 service call /wam/holdCartPose std_srvs/srv/SetBool "data: true"` |
| `/wam/gravityCompensate` | `std_srvs/SetBool` | `ros2 service call /wam/gravityCompensate std_srvs/srv/SetBool "data: true"` |
| `/wam/setVelocityLimit` | [`wam_srvs/VelocityLimit`](wam_srvs/srv/VelocityLimit.srv) | `ros2 service call /wam/setVelocityLimit wam_srvs/srv/VelocityLimit "velocity_limit: 1.0"` |
| `/wam/moveToJointPosition` | [`wam_srvs/JointMove`](wam_srvs/srv/JointMove.srv) | See below. |
| `/wam/moveToCartPosition` | [`wam_srvs/CartPositionMove`](wam_srvs/srv/CartPositionMove.srv) | `ros2 service call /wam/moveToCartPosition wam_srvs/srv/CartPositionMove "position: {x: 0.0, y: 0.0, z: 0.0}"` |
| `/wam/moveToCartPose` | [`wam_srvs/CartPoseMove`](wam_srvs/srv/CartPoseMove.srv) | See `wam_srvs/srv/CartPoseMove.srv`. |
| `/wam/moveToCartOrientation` | [`wam_srvs/CartOrientationMove`](wam_srvs/srv/CartOrientationMove.srv) | `ros2 service call /wam/moveToCartOrientation wam_srvs/srv/CartOrientationMove "orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}"` |
| `/wam/moveToRandomJointPosition` | `std_srvs/Empty` | *(sim only)* `ros2 service call /wam/moveToRandomJointPosition std_srvs/srv/Empty` |

`/wam/moveToJointPosition` example:
```sh
ros2 service call /wam/moveToJointPosition wam_srvs/srv/JointMove "joint_state:
  header: {stamp: {sec: 0, nanosec: 0}, frame_id: ''}
  name: ['']
  position: [0, 0, 0, 0, 0, 0, 0]
  velocity: [0]
  effort: [0]"
```

### FTS services
| Service | Type | Example |
| --- | --- | --- |
| `/FTS/Tare` | `std_srvs/Trigger` | `ros2 service call /FTS/Tare std_srvs/srv/Trigger` |

### BarrettHand services
| Service | Type | Example |
| --- | --- | --- |
| `/bhand/idle` | `std_srvs/Trigger` | `ros2 service call /bhand/idle std_srvs/srv/Trigger` |
| `/bhand/closeGrasp` | `std_srvs/Trigger` | `ros2 service call /bhand/closeGrasp std_srvs/srv/Trigger` |
| `/bhand/openGrasp` | `std_srvs/Trigger` | `ros2 service call /bhand/openGrasp std_srvs/srv/Trigger` |
| `/bhand/openSpread` | `std_srvs/Trigger` | `ros2 service call /bhand/openSpread std_srvs/srv/Trigger` |
| `/bhand/closeSpread` | `std_srvs/Trigger` | `ros2 service call /bhand/closeSpread std_srvs/srv/Trigger` |
| `/bhand/moveToFingerPositions` | [`bhand_srvs/FingerPosition`](bhand_srvs/srv/FingerPosition.srv) | `ros2 service call /bhand/moveToFingerPositions bhand_srvs/srv/FingerPosition "position: [0, 0, 0]"` |
| `/bhand/moveToGraspPosition` | [`bhand_srvs/GraspPosition`](bhand_srvs/srv/GraspPosition.srv) | `ros2 service call /bhand/moveToGraspPosition bhand_srvs/srv/GraspPosition "position: 0.0"` |
| `/bhand/moveToSpreadPosition` | [`bhand_srvs/SpreadPosition`](bhand_srvs/srv/SpreadPosition.srv) | `ros2 service call /bhand/moveToSpreadPosition bhand_srvs/srv/SpreadPosition "position: 0.0"` |
| `/bhand/moveToFingerVelocities` | [`bhand_srvs/FingerVelocity`](bhand_srvs/srv/FingerVelocity.srv) | `ros2 service call /bhand/moveToFingerVelocities bhand_srvs/srv/FingerVelocity "velocity: [0, 0, 0]"` |
| `/bhand/moveToGraspVelocity` | [`bhand_srvs/GraspVelocity`](bhand_srvs/srv/GraspVelocity.srv) | `ros2 service call /bhand/moveToGraspVelocity bhand_srvs/srv/GraspVelocity "velocity: 0.0"` |
| `/bhand/moveToSpreadVelocity` | [`bhand_srvs/SpreadVelocity`](bhand_srvs/srv/SpreadVelocity.srv) | `ros2 service call /bhand/moveToSpreadVelocity bhand_srvs/srv/SpreadVelocity "velocity: 0.0"` |

### Perception Palm services
*(Available once `perception_palm_node` is ported to ROS 2.)*
| Service | Type | Description |
| --- | --- | --- |
| `/barrett/palm/set_led_on` | `std_srvs/SetBool` | Turn the palm LED on/off. |
| `/barrett/palm/set_laser_on` | `std_srvs/SetBool` | Turn the palm laser projector on/off. |

## Directory Structure

```
barrett-ros2-pkg/
├── wam_node/                     # ROS 2 WAM/BarrettHand/FTS hardware node
│   ├── launch/
│   │   ├── wam_node.launch.py                 # Native: runs wam_node (stdin attached for zeroing)
│   │   ├── perception_palm_mono.launch.py     # Native: usb_cam (mono) + rviz2 + static TF
│   │   └── perception_palm_stereo.launch.py   # Native: usb_cam (stereo) + rviz2 + static TF
│   ├── src/                      # wam_node.cpp + publisher/subscriber/service headers
│   ├── CMakeLists.txt
│   └── package.xml
├── wam_sim/                      # ROS 2 simulation (RViz + optional ros2_control)
│   ├── config/                   # RViz configs (wam_config.rviz, bhand_config.rviz)
│   ├── launch/
│   │   ├── wam_sim.launch.py                   # Native: GUI-jog viz or ros2_control mock hardware
│   │   ├── wam_empty_sim.launch.py             # Native: robot_state_publisher + rviz2
│   │   ├── wam4dof/  wam7dof/                  # URDFs + meshes per configuration
│   ├── CMakeLists.txt
│   └── package.xml
├── wam_demos/                    # ROS 2 teach & play (CSV trajectories)
├── wam_msgs/  wam_srvs/          # ROS 2 WAM interfaces
├── bhand_msgs/  bhand_srvs/      # ROS 2 BarrettHand interfaces
├── src/                          # Legacy ROS 1 packages (reference / porting)
│   ├── perception_palm/          # IR/LED/laser driver (palm_mcp.cpp) — needs rclcpp port
│   ├── wam_sim_node/             # ROS 1 physics sim node
│   ├── wam_moveit_config/        # ROS 1 MoveIt config
│   ├── wam_description/          # xacro/URDF sources
│   └── wam_msgs/  wam_srvs/  bhand_msgs/  bhand_srvs/  wam_demos/
├── build.sh                      # Build all ROS 2 packages
├── source.sh                     # Source ROS 2 distro + all install spaces
├── clean.sh
├── buildROS1.sh  sourceROS1.sh   # Legacy ROS 1 scripts (not used by the ROS 2 workflow)
├── CONTRIBUTING.md  CHANGELOG.md  LICENSE  VERSION
└── README.md
```

## Contributing

Please see [CONTRIBUTING.md](CONTRIBUTING.md).

## Resources

- [ROS 2 documentation](https://docs.ros.org/en/humble/)
- [Libbarrett](https://git.barrett.com/software/libbarrett)
- [ros2_control](https://control.ros.org/)
- [usb_cam](https://github.com/ros-drivers/usb_cam)
