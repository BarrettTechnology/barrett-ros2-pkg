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
Perform an install of [ROS 2 Dashing Diademata](https://index.ros.org/doc/ros2/Installation/Dashing/). You will need the `robot_state_publisher` and `ros1_bridge` packages (included in the full install) to run the wam simulator.
```sh
sudo apt-get install ros-dashing-robot-state-publisher
sudo apt-get install ros-dashing-ros1-bridge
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
Navigate to the barrett-ros2-pkg folder and run the build script:
```sh
cd ~/barrett-ros2-pkg/
./build.sh
```

### Running the simulation
Source ROS1 and build all the packages by sourcing the `source_ros1.sh`:
```sh
source source_ros1.sh
```
Source ROS2 and all the packages by running the source script:
```sh
source source.sh
```
Launch the simulation: `ros2 launch wam_sim wam_sim.launch.py`

Alternatively, you can choose to run a demo simulation, that moves the WAM to random joint positions within the it's joint limits: `ros2 launch wam_sim wam_rand_sim.launch.py`
### Running WAM Services
Run the `wam_moveHome` home executable:
```sh
ros2 run wam_node wam_moveHome
```
This allows you to command the WAM to move to its home position. 
To test the service, run the `wam_test` executable in another terminal:
```sh
ros2 run wam_node wam_test
```
This calls the `wam/moveHome` service once. You can run the WAM simulation or echo the `/joint_states` topic to monitor is the WAM successfully moved home.

Source the ros1 package and run the `wam_pose` launch file for ros1 in another terminal 
```sh
source source_ros1.sh
roslaunch wam_pose wam_pose
```
This launches the ros1 packages, and uses the ros1 bridge with moveit! to compute forward kinematics and get the end effector pose.
## Contributing

Please see [CONTRIBUTING.md](CONTRIBUTING.md)

## Resources

[moveit](http://wiki.ros.org/moveit)

