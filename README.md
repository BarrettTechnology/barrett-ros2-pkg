
# barrett-ros2-pkg
> ROS2 package for the Barrett WAM and related products

**Current CI Status**: [![Build Status](https://git.barrett.com/software/barrett-ros2-pkg/badges/devel/build.svg)](https://git.barrett.com/software/barrett-ros2-pkg/pipelines)

<!-- TOC depthFrom:1 depthTo:4 withLinks:1 updateOnSave:1 orderedList:0 -->

- [barrett-ros2-pkg](#barrett-ros2-pkg)
	- [Overview](#overview)
	- [Pre-Requisites](#pre-requisites)
	- [Installation](#installation)
	- [Running WAM Simulation](#running-wam-simulation)
	- [Running standalone BarrettHand Simulation](#running-standalone-barretthand-simulation)
	- [Running WAM Node](#running-wam-node)
	- [Running Perception Palm](#running-perception-palm)
	- [Running WAM Demos](#running-wam-demos)
		- [Teach and Play](#teach-and-play)
	- [Subscribed Topics](#subscribed-topics)
	- [Published Topics](#published-topics)
	- [Services](#services)
		- [WAM Services](#wam-services)
		- [BarrettHand Services](#barretthand-services)
    - [Directory Structure](#directory-structure)
	- [Contributing](#contributing)
	- [Resources](#resources)

<!-- /TOC -->

## Overview

This repository includes the following components:
- wam_sim - a WAM simulation
- TBD

## Pre-Requisites
Perform an install of ROS 2 Dashing Diademata [via Debian](https://index.ros.org//doc/ros2/Installation/Dashing/Linux-Install-Debians/) (recommended) or [source](https://index.ros.org/doc/ros2/Installation/Dashing/Linux-Development-Setup/). You will need the `robot_state_publisher` package to run the wam simulator:
```sh
sudo apt-get install ros-dashing-robot-state-publisher
```
Install libudev and wstool:
```sh
sudo apt-get update
sudo apt-get install libudev-dev
sudo apt-get install python-wstool
```
Install the camera driver (needed for the `perception_palm` package):
```sh
sudo apt-get install ros-melodic-camera-umd
```
You will also need the `ros1_bridge` package. In order to use custom `msg` and `srv` files with the ROS1 bridge, it needs to be built from source. Clone the git repository in a new workspace (it will be built after building the custom `msg` and `srv` files) and install it's dependencies.
```sh
sudo apt-get install ros-dashing-launch*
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
Also, perform an install of [ROS Melodic](http://wiki.ros.org/melodic/Installation/Ubuntu) (needed for ```wam_sim```). 
You will also need the `moveit` , `joint-state-controller` , `joint-trajectory-controller`  and `position-controllers` packages:
```sh
sudo apt-get install ros-melodic-moveit
sudo apt-get install ros-melodic-position-controllers
sudo apt-get install ros-melodic-joint-state-controller
sudo apt-get install ros-melodic-joint-trajectory-controller
```
**Do not source or add any of the ROS distros to `bashrc`**.

Also install [Libbarrett 2.0.0](https://git.barrett.com/software/libbarrett), which is a real-time controls library written in C++ that runs the WAM Arm.
## Installation
Clone the repo to your home directory:
```sh
cd ~
git clone https://git.barrett.com/software/barrett-ros2-pkg.git
```
Build the `barrett-ros2-pkg` and the `ros1_bridge ` packages:
```sh
cd ~/barrett-ros2-pkg/
sudo -s
source /opt/ros/melodic/setup.bash
./buildROS1.sh
exit
source ~/barrett-ros2-pkg/sourceROS1.sh
./build.sh
source ~/barrett-ros2-pkg/source.sh
cd ~/ros1-bridge-ws
colcon build --symlink-install --packages-select ros1_bridge --cmake-force-configure
```
Source the `ros1_bridge` before running any of the launch files, or add it to `bashrc`:
```sh
echo 'source ~/ros1-bridge-ws/install/local_setup.bash' >> ~/.bashrc
```
## Running WAM Simulation
**Note: The simulation requires a new terminal with ROS2 sourced first, and then ROS1. This is a requirement to run the ```ros1_bridge```.**

Source ROS2 and all the packages by running the source script:
```sh
source ~/barrett-ros2-pkg/source.sh
```
Source ROS1 and build all the packages by sourcing the `sourceROS1.sh`:
```sh
source ~/barrett-ros2-pkg/sourceROS1.sh
```
Launch the simulation: 
```sh
ros2 launch wam_sim wam_sim.launch.py dof:=<4/7> bhand:=<true/false> fts:=<true/false> mono_camera:=<true/false> stereo_camera:=<true/false>
```

## Running Standalone BarrettHand Simulation
**Note: The simulation requires a new terminal with ROS2 sourced first, and then ROS1. This is a requirement to run the ```ros1_bridge```.**

Source ROS2 and all the packages by running the source script:
```sh
source ~/barrett-ros2-pkg/source.sh
```
Source ROS1 and build all the packages by sourcing the `sourceROS1.sh`:
```sh
source ~/barrett-ros2-pkg/sourceROS1.sh
```
Launch the simulation: 
```sh
ros2 launch wam_sim wam_sim.launch.py bhand:=<true> fts:=<true/false>
```

## Running WAM Node
**Note: The WAM Node requires a new terminal with ROS2 sourced first, and then ROS1. This is a requirement to run the ```ros1_bridge```.**
Source ROS1 and ROS2 in a new terminal and launch ```wam_node``` **with the WAM Arm or BarrettHand connected via the CAN bus**:
```sh
source ~/barrett-ros2-pkg/source.sh
source ~/barrett-ros2-pkg/sourceROS1.sh
ros2 launch wam_node wam_node.launch.py
```

## Running Perception Palm

### Set up cameras:
1. **Connect the Perception Palm to the PC** before completing the following steps.

2. Edit the launch file to confirm camera setup parameters.
```
gedit ~/barrett-ros2-pkg/src/perception_palm/launch/perception_palm.launch
```
Ensure that the launch file targets the correct devices. By default, the two cameras are `/dev/video0` and `/dev/video1`. However, if you have other cameras on your system, this may be different. List the video devices with
    ```
    ls /dev/video*
    ```
    to see if you have extra video devices. To determine which devices are correct, you can use a program such as `guvcview`:
    ```
     sudo apt install guvcview
    guvcview -d /dev/video0
    ```
Check if running the command above with `dev/video0` and/or `dev/video1` shows output from the camera. If you need to change the default device(s), edit the lines in the launch file that look like this:
    ```
    <param name="device" type="string" value="/dev/video0" />
    ```
    

3. Load the correct camera module. For one camera
```
sudo rmmod uvcvideo
sudo modprobe uvcvideo
```
    or two cameras
```
sudo rmmod uvcvideo
sudo modprobe uvcvideo quirks=128
```

*Notes*

Two cameras can be used simultaneously at a maximum resolution of 320 x 240 and a single camera can be used at a maximum resolution of 1600 x 1200. For information on maximum camera resolutions, refer to the spec sheet.

The camera with the red filter is physically installed with 180 degrees shift. So, in this configuration the camera with red filter is rotated by 180 degrees. Make sure that the appropriate camera (left/right) is shifted while configuring based on the corresponding device ennumerations (/dev/video0 or /dev/video1). The necessary changes can be made in the launch/perception_palm.launch file.

### Calibration

**IR Range finder**

**The IR range finder needs to be calibrated for the first time before using it.** It will work without calibration but it might not be accurate. Follow the instructions below to calibrate it. This step can be skipped if you do not want to use the IR or if the IR range finder is already calibrated.
```
cd ~/barrett-ros-pkg/src/perception_palm/include/MCP2210-Library
make
sudo ./dist/Debug/GNU-Linux-x86/ir_calibrate
```
Follow the onscreen instructions.

**Cameras**

Please refer to the ROS [Stereo](http://wiki.ros.org/camera_calibration/Tutorials/StereoCalibration)/[Monocular](http://wiki.ros.org/camera_calibration/Tutorials/MonocularCalibration) calibration package. This step is completely optional. The cameras would work even if this step is skipped.

### Running the demo

1. Configure the cameras (every time you plug in the Perception Palm or reboot the computer). For one camera
```
sudo rmmod uvcvideo
sudo modprobe uvcvideo
```
    or two cameras
```
sudo rmmod uvcvideo
sudo modprobe uvcvideo quirks=128
```

2. Become the root user to access the drivers and run the demo. For one camera:
```
sudo -s
source ~/barrett-ros2-pkg/source.sh
source ~/barrett-ros2-pkg/sourceROS1.sh
ros2 launch wam_node perception_palm_mono.launch.py
```
    or two cameras
```
sudo -s
source ~/barrett-ros2-pkg/source.sh
source ~/barrett-ros2-pkg/sourceROS1.sh
ros2 launch wam_node perception_palm_stereo.launch.py```

4. To quit, press Ctrl-C. Then type `exit` to return to a regular terminal.

*Troubleshooting*

If the camera node fails to start in step 2, make sure the configuration you chose in step 1 matches the configuration in the launch file. See the "Set up cameras" section for details.


### Accessing the sensors

While the demo is running you can access the sensors from a separate terminal.
*Note: If you encounter a segmentation fault when launching rviz, make sure you're using the correct configuration file, then wait a moment and try again.*

#### LED

The LED can be turned off and on by calling the service barrett/palm/set_led_on.<br />
```	
rosservice call barrett/palm/set_led_on ['True']
rosservice call barrett/palm/set_led_on ['False']
```

#### Laser

The Laser can be turned off and on by calling the service barrett/palm/set_laser_on.<br />
```	
rosservice call barrett/palm/set_laser_on ['True']
rosservice call barrett/palm/set_laser_on ['False']
```

#### IR Range finder

The IR range finder publishes the range information as a sensor_msgs/Range message, at 1Hz to the topic barrett/palm/ir/range<br />
```
rostopic echo barrett/palm/ir/range
```

#### Camera

By default, the two camera feeds are published at the rate of 30 fps with a resolution of 320x240 px. They are published to the topics, barrett/palm/left/image_raw and barrett/palm/right/image_Raw.<br />
While using the monocular camera mode, the images are published at the rate of 30 fps with a resolution of 1600 x 1200 to the topic barrett/palm/image_raw.<br />

### Networking

This is required if you use run the ROS nodes across multiple computers. The below instructions are to setup the perception palm on the XWAM and to control it from a remote host.

In the host computer, open a new terminal and ssh into the XWAM
```
ssh summit@*xwam's ip address*
```
Enter the XWAM's password and open the hosts file
```
sudo vi /etc/hosts
```
Add the IP address of the remote host machine to the list and name it
```
*remote host's ip address* *remote host's name*
```
Save and exit it. Set the XWAM to be the ROS MASTER
```
export ROS_MASTER_URI=http://*XWAM's ip address*:11311
```
Open a new terminal and edit the host file in the host machine as above
```
sudo vi /etc/hosts
```
In the host machine, name the IP address of the xwam
```
*xwam's ip address* summit
```
Save and exit it. Update the ROS_MASTER as the XWAM in the host machine
```
export ROS_MASTER_URI=http://*XWAM's ip address*:11311
```

P.S: The ROS_MASTER_URI variable would be active as long as the terminal is open. If the terminal is closed and restarted, the ROS_MASTER_URI needs to be updated.
For more information on ROS network configuration refer to [ROS documentation](http://wiki.ros.org/ROS/NetworkSetup).

### Troubleshooting

Trying to restart the perception_palm package multiple times might fail with an error "Error setting SPI Parameters".
This can be solved by unplugging and plugging back the USB to the port.

## Running WAM Demos
##### Teach and Play
Run either ```wam_node``` or ```wam_sim``` as described above.

**To teach**, in a new terminal, source ROS1 and the ```wam_demos``` package, and run the ```teach``` executable:
```sh
source ~/barrett-ros2-pkg/sourceROS1.sh
rosrun wam_demos teach -n <bag-name> -t <record-type>
```
The ```-n <bag-name>``` field is optional and can be used to specify a name for the saved rosbag. The ```-t <record_type>``` field is optional and can be used to specify the record type for the saved trajectory. Possible values are:
- **jp**: Record trajectory using joint positions
- **jv**: Record trajectory using joint velocities
- **tp**: Record trajectory using tool poses
- **tv**: Record trajectory using tool velocities
 
The rosbags are saved in the ```wam_rosbags``` folder.

**To play**, source ROS1 and the ```wam_demos``` package and run the ```play``` executable:
```sh
source ~/barrett-ros2-pkg/sourceROS1.sh
rosrun wam_demos <bag-name>
```
## Subscribed Topics:
To check all the available Topics, run either ```wam_node``` or ```wam_sim``` as described above, and run ```ros2 topic list```

* **`/wam/RTJointPositionCMD`** **Type**: *wam_msgs/RTJointPositions*

Topic to command continuous joint positions to the WAM. 
* **`/wam/RTLinearandAngularVelocityCMD`** **Type**: *wam_msgs/RTLinearandAngularVelocity*

Topic to command continuous linear and angular velocities to the end-effector of the WAM. 
* **`/wam/RTAngularVelocityCMD`** **Type**: *wam_msgs/RTAngularVelocity*

Topic to command continuous angular velocities to the end-effector of the WAM.
* **`/wam/RTLinearVelocityCMD`** **Type**: *wam_msgs/RTLinearVelocity*

Topic to command continuous linear velocities to the end-effector of the WAM.
* **`/wam/RTCartPositionCMD`** **Type**: *wam_msgs/RTCartPosition*

Topic to command continuous end-effector cartesian positions to the WAM. 
* **`/wam/RTCartPoseCMD`** **Type**: *wam_msgs/RTCartPose*

 Topic to command continuous end-effector cartesian poses to the WAM.
* **`/wam/RTCartOrientationCMD`** **Type**: *wam_msgs/RTCartOrientation*

 Topic to command continuous end-effector cartesian orientations to the WAM.
* **`/wam/RTJointVelocityCMD`** **Type**: *wam_msgs/RTJointVelocities*

Topic to command continuous joint velocities to the WAM.

## Published Topics:
To check all the available Topics, run either ```wam_node``` or ```wam_sim``` as described above, and run ```ros2 topic list```

* **`/wam/ToolPose`** **Type**: [*geometry_msgs/PoseStamped*](http://docs.ros.org/melodic/api/geometry_msgs/html/msg/PoseStamped.html)

Current end-effector pose of the WAM 
* **`/joint_states`** **Type**: [*sensor_msgs/JointState*](http://docs.ros.org/melodic/api/sensor_msgs/html/msg/JointState.html)

Current joint positions of the WAM

## Services

### Wam Services:
To check all the available services, run either ```wam_node``` or ```wam_sim``` as described above, and run ```ros2 service list```
* **`/wam/moveToRandomPosition`** **Type**: *std_srvs/Empty*

Only available for `wam_sim`. Moves WAM to a random position
* **`/wam/moveToJointPosition`** **Type**: *wam_srvs/JointMove*

Service to command a single goal joint position to the WAM. Returns `true` on success and `false` on failure.
* **`/wam/moveToCartOrientation`** **Type**: *wam_srvs/CartOrientationMove*

 Service to command a single goal end-effector cartesian orientation to the WAM. Returns `true` on success and `false` on failure.
* **`/wam/moveToCartPosition`** **Type**: *wam_srvs/CartPositionMove*

Service to command a single goal end-effector cartesian position to the WAM. Returns `true` on success and `false` on failure.
* **`/wam/moveToCartPose`** **Type**: *wam_srvs/CartPoseMove*

Service to command a single goal end-effector cartesian pose to the WAM. Returns `true` on success and `false` on failure.
* **`/wam/moveToJointTrajectory`** **Type**: *wam_srvs/JointTrajectoryMove*

Service to command a single goal joint trajectory to the WAM. Returns `true` on success and `false` on failure.
* **`/wam/moveHome`** **Type**: *wam_srvs/MoveToHome*

Service to command the WAM to it's home position. Returns `true` on success and `false` on failure.
* **`/wam/idle`** **Type**: *wam_srvs/Idle*

Service to command the WAM to idle. This terminates the position controller (if active).
* **`/wam/holdCartPosition`** **Type**: *wam_srvs/HoldCartPosition*

Service to command the WAM to hold it's current end-effector cartesian position. The request field can be set to `false` to deactivate an existing hold, or `true` to activate one.
* **`/wam/holdJointPosition`** **Type**: *wam_srvs/HoldJointPosition*

Service to command the WAM to hold it's current joint position. The request field can be set to `false` to deactivate an existing hold, or `true` to activate one.
* **`/wam/holdCartOrientation`** **Type**: *wam_srvs/HoldCartOrientation*

Service to command the WAM to hold it's current end-effector cartesian orientation. The request field can be set to `false` to deactivate an existing hold, or `true` to activate one.
* **`/wam/holdCartPose`** **Type**: *wam_srvs/HoldCartPose*

Service to command the WAM to hold it's current end-effector cartesian pose. The request field can be set to `false` to deactivate an existing hold, or `true` to activate one.
* **`/wam/gravityCompensate`** **Type**: *wam_srvs/GravityCompensate*

Service to command the WAM to activate or deactivate gravity compensation.
* **`/wam/setVelocityLimit`** **Type**: *wam_srvs/VelocityLimit*

Service to set a joint velocity limit for the WAM. Default value: 1rad/s.

### BarrettHand Services:
* **`/bhand/closeGrasp`** **Type**: *bhand_srvs/CloseGrasp*

Service to close the BarrettHand grasp.
* **`/bhand/openGrasp`** **Type**: *bhand_srvs/OpenGrasp*

Service to open the BarrettHand grasp.
* **`/bhand/openSpread`** **Type**: *bhand_srvs/OpenSpread*

Service to open the BarrettHand Spread.
* **`/bhand/closeSpread`** **Type**: *bhand_srvs/CloseSpread*

Service to close the  BarrettHand Spread.

* **`/bhand/moveToFingerPositions`** **Type**: *bhand_srvs/FingerPosition*

Service to move the BarrettHand fingers to commanded position.
* **`/bhand/moveToGraspPosition`** **Type**: *bhand_srvs/GraspPosition*

Service to move the BarrettHand grasp to desired position
* **`/bhand/moveToSpreadPosition`** **Type**: *bhand_srvs/SpreadPosition*

Service to move the BarrettHand spread to desired position
* **`/bhand/moveToFingerVelocities`** **Type**: *bhand_srvs/FingerVelocity*

Service to command the BarrettHand Fingers to move at a desired velocity. The fingers move until they reach their joint limits, or until **`bhand/idle`** is called. 
* **`/bhand/moveToGraspVelocity`** **Type**: *bhand_srvs/GraspVelocity*

Service to command the BarrettHand Grasp to move at a desired velocity. The grasp moves until they reach their joint limits, or until **`bhand/idle`** is called. 
* **`/bhand/moveToSpreadVelocity`** **Type**: *bhand_srvs/SpreadVelocity*

Service to command the BarrettHand Spread to move at a desired velocity. The spread moves until they reach their joint limits, or until **`bhand/idle`** is called.

## Directory Structure
```
├── .gitlab 
├── bhand_srvs                    # BarrettHand srv package for ROS2
├── docs                          # Documentation files
├── scripts                       # Scripts
├── src                           # ROS1 Packages 
│	├── bhand_moveit              # Moveit autogenerated configuration package with some changes made for BarrettHand
│	├── bhand_srvs                # BarrettHand srv package for ROS1
│	├── wam4dof                   # Description package for the WAM. Contains URDF's and mesh files
│	│	├── config                # Configuration files for WAM joint names (not used)
│	│	├── launch				  # Launch files for visualizing URDF (not used)
│	│	├── meshes                # Contains mesh files for the WAM
│	│	└── urdf			      # Contains URDF's for 4DOF WAM
│ └── ...
│	├── wam7dof                   # Description package for the WAM. Contains URDF's and mesh files
│	│	├── config                # Configuration files for WAM joint names (not used)
│	│	├── launch				  # Launch files for visualizing URDF (not used)
│	│	├── meshes                # Contains mesh files for the WAM
│	│	└── urdf			      # Contains URDF's for 7DOF WAM
│ └── ...
│	├── wam_demos                 # Wam Demos package, contains teach-and-play demo
│	├── wam_moveit                # Moveit autogenerated configuration package with some changes made for 4DOF WAM
│	├── wam_moveit_7w             # Moveit autogenerated configuration package with some changes made for 7DOF WAM
│	├── wam_moveit_7w_fts         # Moveit autogenerated configuration package with some changes made for 7DOF WAM with Force/Torque Sensor
│	├── wam_moveit_7w_hand        # Moveit autogenerated configuration package with some changes made for 7DOF WAM with BarrettHand
│	├── wam_moveit_7w_hand_fts    # Moveit autogenerated configuration package with some changes made for 7DOF WAM with Force/Torque Sensor
│	├── wam_moveit_fts            # Moveit autogenerated configuration package with some changes made for 4DOF WAM with Force/Torque Sensor
│	├── wam_moveit_hand           # Moveit autogenerated configuration package with some changes made for 4DOF WAM with BarrettHand
│	├── wam_moveit_hand_fts       # Moveit autogenerated configuration package with some changes made for 4DOF WAM with BarrettHand and Force/Torque Sensor
│	├── wam_msgs                  # ROS1 WAM messages package for Real-Time control
│	├── wam_sim_node              # ROS1 package to control wam_sim
│	├── wam_srvs                  # ROS1 WAM service package
│	└── CMakeLists.txt            # Autogenerated by catkin
└── ...
├── wam_msgs                      # WAM messages package for ROS2 
├── wam_node                      # ROS2 WAM Node package, wrapper for Libbarrett 
├── wam_sim                       # ROS2 WAM simulation package, interfaces with wam_sim_node 
├── wam_srvs                      # WAM service packages for ROS2
├── .gitignore
├── .gitlab-ci.yml
├── CHANGELOG.md
├── CONTRIBUTING.md
├── LICENSE
├── README.md
├── VERSION
├── build.sh                      # Script to build ROS2 packages
├── buildROS1.sh                  # Script to build ROS1 packages
├── clean.sh                      # Script to clean cmake and catkin files 
├── source.sh                     # Script to source ROS2 packages 
└── sourceROS1.sh                 # Script to source ROS1 packages
```
## Contributing
Please see [CONTRIBUTING.md](CONTRIBUTING.md)

## Resources

[moveit](http://wiki.ros.org/moveit)
