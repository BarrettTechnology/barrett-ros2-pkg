cmake_minimum_required(VERSION 2.8.3)
project(wam_demos)

find_package(catkin REQUIRED COMPONENTS
  wam_srvs
  wam_msgs
  rosbag
)
catkin_package(
  LIBRARIES
  CATKIN_DEPENDS
  wam_srvs
  wam_msgs
  rosbag
)
include_directories(
  ${catkin_INCLUDE_DIRS}
)
add_definitions(
   -std=c++11
 )
add_executable(wam_teach_and_play  
    src/wam_teach_and_play.cpp
)
target_link_libraries(wam_teach_and_play ${catkin_LIBRARIES})
