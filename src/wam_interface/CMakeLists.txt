cmake_minimum_required(VERSION 2.8.3)
project(wam_interface)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  sensor_msgs
  geometry_msgs
  message_generation
  trajectory_msgs
)

add_message_files(
  FILES
  RTJointPositions.msg
  RTCartPosition.msg
  RTCartOrientation.msg
  RTCartPose.msg
  RTLinearVelocity.msg
  RTAngularVelocity.msg
  RTLinearandAngularVelocity.msg
  RTJointVelocities.msg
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
  CartOrientationMove.srv
  CartPoseMove.srv
  JointTrajectoryMove.srv
  CartPositionMove.srv
  JointMove.srv
  VelocityLimit.srv
)

generate_messages(
  DEPENDENCIES
  sensor_msgs
  geometry_msgs
  trajectory_msgs
)

catkin_package(
  CATKIN_DEPENDS message_runtime)

