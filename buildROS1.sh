source /opt/ros/melodic/setup.bash
cd ~/barrett-ros2-pkg
catkin_make install --pkg wam_interface
catkin_make install --pkg bhand_interface
source ~/barrett-ros2-pkg/devel/setup.bash
catkin_make install --pkg wam_sim_node
catkin_make install --pkg wam_demos
catkin_make