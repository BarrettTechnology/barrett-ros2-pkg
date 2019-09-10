source /opt/ros/melodic/setup.bash
cd ~/barrett-ros2-pkg
catkin_make wam_srvs
catkin_make wam_msgs
source ~/barrett-ros2-pkg/devel/setup.bash
catkin_make install
source ~/barrett-ros2-pkg/devel/setup.bash

