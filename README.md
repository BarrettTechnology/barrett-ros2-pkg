# wam_sim

### Pre-Requisites
Perform an install of [ROS 2 Dashing Diademata](https://index.ros.org/doc/ros2/Installation/Dashing/). You will need the robot_state_publisher package (included in the full install) to run the wam simulator.
```sh
sudo apt-get install ros-dashing-robot-state-publisher
```
You will also need colcon to build the package:
```sh
sudo apt install python3-colcon-common-extensions
```
### Installation instructions
Clone the repo to your home directory:
```sh
cd ~
git clone https://git.barrett.com/software/barrett-ros2-pkg
```
Navigate to the wam_sim folder and build the package:
```sh
cd ~/barrett-ros2-pkg/wam_sim
colcon build
```
Source the WAM simulator:
```sh
source ~/barrett-ros2-pkg/wam_sim/install/setup.bash
```

### Running the simulation
```sh
ros2 launch wam_sim wam_rand_sim.launch.py
```
The above launch file runs a node that generates a random joint position within the specified joint limits, and publishes it to the ```joint_pose``` topic. When RIVZ2 launches, click on file->open config and choose the '''wam_config.rviz''' file in the '''wam_sim''' folder.


