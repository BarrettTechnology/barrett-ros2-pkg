# barrett-ros2-pkg
> ROS2 package for the Barrett WAM and related products

**Current CI Status**: [![Build Status](https://git.barrett.com/software/barrett-ros2-pkg/badges/devel/build.svg)](https://git.barrett.com/software/barrett-ros2-pkg/pipelines)

<!-- TOC depthFrom:1 depthTo:4 withLinks:1 updateOnSave:1 orderedList:0 -->

- [barrett-ros2-pkg](#barrett-ros2-pkg)
	- [Overview](#overview)
	- [Usage](#usage)
	- [Contributing](#contributing)
	- [Resources](#resources)

<!-- /TOC -->

## Overview

This repository includes the following components:
- wam_sim - a WAM simulation
- TBD

### Pre-Requisites
Perform an install of [ROS 2 Dashing Diademata](https://index.ros.org/doc/ros2/Installation/Dashing/). You will need the `robot_state_publisher` package (included in the full install) to run the wam simulator.
```sh
sudo apt-get install ros-dashing-robot-state-publisher
```
You will also need the `ros1_bridge` package. In order to use custom `msg` and `srv` files with the ROS1 bridge, it needs to be built from source. Clone the git repository in a new workspace (it will be built after building the custom `msg` and `srv` files).
```sh
cd ~
mkdir -p ros1-bridge-ws
cd ~/ros1-bridge-ws
git clone https://github.com/ros2/ros1_bridge.git
```
**Do not source or add the ROS distro to `bashrc`**.
You will also need colcon to build the package:
```sh
sudo apt install python3-colcon-common-extensions
```
Also, perform an install of [ROS Melodic](http://wiki.ros.org/melodic/Installation/Ubuntu) (needed for Moveit). You will also need the Moveit package:
```sh
sudo apt-get install ros-melodic-moveit
```
**Do not source or add any of the ROS distros to `bashrc`**.
Also install [Libbarret](https://git.barrett.com/software/libbarrett), which is a real-time controls library written in C++ that runs the WAM Arm.
### Installation instructions
Clone the repo to your home directory:
```sh
cd ~
git clone https://git.barrett.com/software/barrett-ros2-pkg.git
```
Build the `barrett-ros2-pkg` and the `ros1_bridge ` packages.
```sh
cd ~/barrett-ros2-pkg/
source source_ros1.sh
./build.sh
source source.sh
cd ~/ros1-bridge-ws
colcon build --symlink-install --packages-select ros1_bridge --cmake-force-configure
```
Source the `ros1_bridge` before running any of the launch files, or add it to `bashrc`:
```sh
source ~/ros1-bridge-ws/install/local_setup.bash
```
### Running the simulation
**Note: The simulation requires a new terminal with ROS1 sourced first, and then ROS2. This is a requirement to run the ROS1 bridge.**

Source ROS1 and build all the packages by sourcing the `source_ros1.sh`:
```sh
source source_ros1.sh
```
Source ROS2 and all the packages by running the source script:
```sh
source source.sh
```
Launch the simulation: `ros2 launch wam_sim wam_4DOF_sim.launch.py`

Source the ros1 package and run the `wam_pose` launch file for ros1 in another terminal 
```sh
source source_ros1.sh
roslaunch wam_pose wam_pose
```
This launches the ros1 packages, and uses the ros1 bridge with moveit! to compute forward kinematics and get the end effector pose.
### Running WAM Node
Run the `wam_node` executable:
```sh
ros2 run wam_node wam_node
```
**Note: Running the simulation launch files described in the section above will cause conflicts with WAM Node. If you wish to run the simulation alongside WAM Node, run the empty simulation**

```sh
ros2 launch wam_sim wam_empty_4DOF_sim.launch.py
```
## Contributing

Please see [CONTRIBUTING.md](CONTRIBUTING.md)

## Resources

[moveit](http://wiki.ros.org/moveit)

