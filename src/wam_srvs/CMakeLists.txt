cmake_minimum_required(VERSION 2.8.3)
project(wam_srvs)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  message_generation
)

add_service_files(
  FILES
  GravityCompensate.srv
  MoveToHome.srv
  Idle.srv
  HoldJointPosition.srv
  HoldCartPose.srv
  HoldCartPosition.srv
  HoldCartOrientation.srv

)
generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS message_runtime)

