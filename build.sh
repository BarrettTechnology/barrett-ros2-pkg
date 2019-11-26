#!/bin/bash
source /opt/ros/dashing/setup.bash

cd wam_interface
colcon build
source install/setup.bash

cd ../bhand_interface
colcon build
source install/setup.bash

cd ../wam_node
colcon build

cd ../wam_sim
colcon build
cd ..
