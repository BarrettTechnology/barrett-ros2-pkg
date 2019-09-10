source /opt/ros/melodic/setup.bash
cd ~/barrett-ros2-pkg
catkin_make install --pkg wam_srvs
catkin_make install --pkg wam_msgs
source ~/barrett-ros2-pkg/devel/setup.bash
catkin_make install --pkg wam_moveit_node
source ~/barrett-ros2-pkg/devel/setup.bash

