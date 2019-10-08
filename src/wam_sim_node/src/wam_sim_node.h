#ifndef SRC_WAM_MOVEIT_NODE_SRC_WAM_MOVEIT_NODE_
#define SRC_WAM_MOVEIT_NODE_SRC_WAM_MOVEIT_NODE_

#include <thread>
#include <fstream>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include "sensor_msgs/JointState.h"
#include "geometry_msgs/PoseStamped.h"
#include "geometry_msgs/Quaternion.h"
#include "geometry_msgs/Point.h"
#include "geometry_msgs/Twist.h"
#include "trajectory_msgs/JointTrajectory.h"
#include "std_msgs/Bool.h"
#include "wam_srvs/JointMove.h"
#include "wam_srvs/CartPositionMove.h"
#include "wam_srvs/JointTrajectoryMove.h"
#include "wam_srvs/Idle.h"
#include "wam_srvs/CartPoseMove.h"
#include <moveit/move_group_interface/move_group_interface.h>
#include "wam_srvs/HoldCartOrientation.h"
#include "wam_srvs/HoldCartPosition.h"
#include "wam_srvs/HoldCartPose.h"
#include "wam_srvs/CartOrientationMove.h"
#include "wam_srvs/HoldJointPosition.h"
#include "wam_srvs/GravityCompensate.h"
#include "wam_srvs/MoveToHome.h"
#include "wam_srvs/HoldJointPosition.h"
#include "wam_srvs/VelocityLimit.h"
//WAM msgs
#include "wam_msgs/RTJointPositions.h"
#include "wam_msgs/RTJointVelocities.h"
#include "wam_msgs/RTCartPosition.h"
#include "wam_msgs/RTCartOrientation.h"
#include "wam_msgs/RTCartPose.h"
#include "wam_msgs/RTAngularVelocity.h"
#include "wam_msgs/RTLinearVelocity.h"
#include "wam_msgs/RTLinearandAngularVelocity.h"
#include "std_srvs/Empty.h" //for Random Pose Move service

const double kGoalTolerance = 0.01; //defines goal tolerance for moveit control
double kMaxVelocityScalingFactor = 0.1;  //Set a scaling factor for optionally reducing the maximum joint velocity in moveit
//Paths for Zero Calibration Configuration files
const char kZeroCalConfigPath4[] = "/etc/barrett/calibration_data/wam4/zerocal.conf";
const char kZeroCalConfigPath7[] = "/etc/barrett/calibration_data/wam7w/zerocal.conf";
double kRtTimeout_s = 0.5; //timeout for realtime messages
const double kPublishFrequency = 250;
const double kMaxVelocity = 10; //Maximum joint velocity, as specified in srdf files

/** Wam_Node class for controls wam_sim.
*/
template <size_t DOF>
class Wam_Node {
 public:
  robot_state::RobotStatePtr wam_state_;
  /**moveit planning interface for barrett hand*/
  moveit::planning_interface::MoveGroupInterface* bhand_interface_;
  ros::Publisher tool_pose_publisher_;
  ros::Publisher tool_velocity_publisher_;
  ros::Publisher joint_velocity_publisher_;
  ros::Publisher joint_position_publisher_;
  /*  Publisher for trajectory_status. Trajectory Status is true if Joint Velocity > 0*/
  ros::Publisher trajectory_status_publisher_;

  /** Callback for /wam/moveToJointPosition service. 
   *  Sets the target for wam_interface_ to requested joint position and asyncronously executes it. 
   *  Trajectory can be terminated by calling /wam/idle.
   */
  bool jointMoveCb(wam_srvs::JointMove::Request& request, wam_srvs::JointMove::Response& response);

  /** Callback for /wam/moveToCartOrientation service. 
   *  Sets the target for wam_interface_ to requested cartesian orientation and asyncronously executes the trajectory. 
   *  Trajectory can be terminated by calling /wam/idle.
   */
  bool cartOrientationCb(wam_srvs::CartOrientationMove::Request& request, wam_srvs::CartOrientationMove::Response& response);

  /** Callback for /wam/moveToCartPostion service. 
   *  Sets the target for wam_interface_ to requested cartesian position and asyncronously executes the trajectory. 
   *  Trajectory can be terminated by calling /wam/idle.
   */
  bool cartPositionMoveCb(wam_srvs::CartPositionMove::Request& request, wam_srvs::CartPositionMove::Response& response);

  /** Callback for /wam/moveToCartPose service. 
   *  Sets the target for wam_interface_ to requested cartesian pose and asyncronously executes the trajectory. 
   *  Trajectory can be terminated by calling /wam/idle.
   */
  bool cartPoseMoveCb(wam_srvs::CartPoseMove::Request& request, wam_srvs::CartPoseMove::Response& response);

  /** Callback for /wam/moveToRandomPosition service. 
   *  Sets the target for wam_interface_ to a random joint position and asyncronously executes the trajectory.
   *  Trajectory can be terminated by calling /wam/idle.
   */
  bool randomMoveCb(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response);

  /** Callback for /bhand/moveToRandomPosition service. 
   *  Sets the target for bhand_interface_ to a random joint position and asyncronously executes the trajectory.
   */
  bool bhandRandomMoveCb(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response);

  /** Callback for /wam/idle service. 
   *  Stops any trajectory execution, if active.
   */
  bool idleCb(wam_srvs::Idle::Request& request, wam_srvs::Idle::Response& response);

  /** Callback for /wam/moveToJointTrajectory service. 
   *  Sets the target for wam_interface_ to goal trajectory points and executes trajectory.
   *  Trajectory can be terminated by calling /wam/idle.
   */
  bool jointTrajectoryMoveCb(wam_srvs::JointTrajectoryMove::Request& request, wam_srvs::JointTrajectoryMove::Response& response);

  /** Callback for /wam/holdCartPosition service. 
   *  Sets the target for wam_interface_ to current cartesian position. Stops any active trajectory.
   */
  bool holdCartPositionCb(wam_srvs::HoldCartPosition::Request& request, wam_srvs::HoldCartPosition::Response& response);

  /** Callback for /wam/holdCartPose service. 
   *  Sets the target for wam_interface_ to current cartesian pose. Stops any active trajectory.
   */
  bool holdCartPoseCb(wam_srvs::HoldCartPose::Request& request, wam_srvs::HoldCartPose::Response& response);

  /** Callback for /wam/holdJointPosition service. 
   *  Sets the target for wam_interface_ to current joint position. Stops any active trajectory.
   */
  bool holdJointPositionCb(wam_srvs::HoldJointPosition::Request& request, wam_srvs::HoldJointPosition::Response& response);

  /** Callback for /wam/holdCartOrientation service. 
   *  Sets the target for wam_interface_ to current cartesian orientation. Stops any active trajectory.
   */
  bool holdCartOrientationCb(wam_srvs::HoldCartOrientation::Request& request, wam_srvs::HoldCartOrientation::Response& response);

  /** Callback for /wam/gravityCompensate service. 
   *  Does nothing, present for compatibility with code written for wam_node.
   */
  bool gravityCompensateCb(wam_srvs::GravityCompensate::Request& request, wam_srvs::GravityCompensate::Response& response);

  /** Callback for /wam/moveHome service. 
   *  Sets the target for wam_interface_ to home_jp, and asyncronously executes trajectory.
   *  Trajectory can be terminated by calling /wam/idle.
   */
  bool moveHomeCb(wam_srvs::MoveToHome::Request& request, wam_srvs::MoveToHome::Response& response);

  /** Callback for /wam/setVelocityLimit service. 
   *  Sets joint velocity limit for wam_interface_ to requested value. Max velocity in SRDF files is 10rad/s.
   */
  bool setVelocityLimitCb(wam_srvs::VelocityLimit::Request& request, wam_srvs::VelocityLimit::Response& response);

  /** Callback for /wam/RTJointPositionCMD topic.
   *  Directly publishes requested joint position to the /joint_states topic, to visualize in RVIZ.
   */
  void rtJointPositionCb(const wam_msgs::RTJointPositions::ConstPtr& msg);

  /** Callback for /wam/RTLinearandAngularVelocityCMD topic.
   *  Converts Linear and Angular Velocity to Joint Velocity and sets Joint Position based on Joint Velocity for kRtTimeout_s.
   */
  void rtLinearAngularVelocityCb(const wam_msgs::RTLinearandAngularVelocity::ConstPtr& msg);

  /** Callback for /wam/RTAngularVelocityCMD topic.
   *  Converts Angular Velocity to Joint Velocity and sets Joint Position based on Joint Velocity for kRtTimeout_s.
   */
  void rtAngularVelocityCb(const wam_msgs::RTAngularVelocity::ConstPtr& msg);

  /** Callback for /wam/RTLinearVelocityCMD topic.
   *  Converts Linear Velocity to Joint Velocity and sets Joint Position based on Joint Velocity for kRtTimeout_s.
   */
  void rtLinearVelocityCb(const wam_msgs::RTLinearVelocity::ConstPtr& msg);

  /** Callback for /wam/RTCartPositionCMD topic.
   *  Uses inverse kinematics to convert cartesian position to joint position, and publishes
   *  it to the /joint_states topic to visualize in RVIZ.
   */
  void rtCartPositionCb(const wam_msgs::RTCartPosition::ConstPtr& msg);

  /** Callback for /wam/RTCartOrientationCMD topic.
   *  Uses inverse kinematics to convert cartesian orientation to joint position, and publishes
   *  it to the /joint_states topic to visualize in RVIZ.
   */
  void rtCartOrientationCb(const wam_msgs::RTCartOrientation::ConstPtr& msg);

  /** Callback for /wam/RTCartPoseCMD topic.
   *  Uses inverse kinematics to convert cartesian pose to joint position, and publishes
   *  it to the /joint_states topic to visualize in RVIZ.
   */
  void rtCartPoseCb(const wam_msgs::RTCartPose::ConstPtr& msg);

  /** Callback for /wam/RTJointVelocityCMD topic.
   *  Updates joint positions based on joint velocity for kRtTimeout_s time, and publishes it to the /joint_states
   *  topic to visualize in RVIZ.
   */
  void rtJointVelocityCb(const wam_msgs::RTJointVelocities::ConstPtr& msg);

  /** Subscriber Callback function for Current Joint Position. Updates current_joint_position_ at each step.*/
  void currentJointPositionCb(const sensor_msgs::JointState::ConstPtr& msg);

  /** Returns Tool Velocity. 
   * Tool Velocity = (current_tool_position_-previous_tool_position_)/(current_velocity_pub_time_-previous_velocity_pub_time_) */
  geometry_msgs::Twist calcToolVelocity();

  /** Returns Joint Velocity.
   * Joint Velocity = (current_joint_position_-previous_joint_position_)/(current_velocity_pub_time_-previous_velocity_pub_time_) */
  sensor_msgs::JointState calcJointVelocity();

  /**Publishes current Tool Pose, Joint Velocity and Tool Velocity */
  void publishWAM();

  /** Constructor for Wam_Node. Moves WAM to Home Joint Positions, since URDF
   * starts with all joint values at 0
   */
  Wam_Node(moveit::planning_interface::MoveGroupInterface& wam_interface__,
           ros::Publisher joint_position_publisher__);
 private:
  /** Parses the Zero Cal config file and returns Joint Positions for Home pose.*/ 
  std::vector<double> parseHomeData();
  /**moveit planning interface for WAM*/
  moveit::planning_interface::MoveGroupInterface& wam_interface_;
  geometry_msgs::Twist tool_velocity_;
  geometry_msgs::PoseStamped current_tool_pose_;
  sensor_msgs::JointState home_jp_;
  ros::Time previous_velocity_pub_time_, current_velocity_pub_time_;
  /** current and previous joint position, tool orientations and tool positions for tool and joint velocity publishers */
  std::vector<double> current_tool_rpy_, previous_tool_rpy_;
  geometry_msgs::Point current_tool_position_, previous_tool_position_;
  /** Indicates if first_publish_ has been made. */ 
  bool first_publish_;
  sensor_msgs::JointState current_joint_position_, previous_joint_position_;
  /** Indicates whether RT Velocity command is active. 
   * If /wam/idle is called, this is set to false to stop RT trajectory. */
  bool rt_velocity_status_;
  //Checks if first RT message has been received
  bool first_rt_msg_;
  /**True if a trajectory is currently active. */
  bool trajectory_status_;

  /**Callback for joint Veloity Move Thread, used for Real-Time joint and cartesian velocity commands.
    Updates joint positions based on a goal velocity for a set amount of time.
    rt_goal_velocity_, rt_trajectory_duration_, update_rt_ have to be set before calling.*/
  void jointVelocityThreadCb();
  /** Goal Velocity to apply to the WAM. */
  std::vector<double> rt_goal_velocity_;
  /** Time over which to apply joint velocity. */
  double rt_trajectory_duration_;
  /** Notify if goal velocity has been updated. */
  bool update_rt_;
};

template <size_t DOF>
Wam_Node<DOF>::Wam_Node(
    moveit::planning_interface::MoveGroupInterface& wam_interface__,
    ros::Publisher joint_position_publisher__)
    : wam_interface_(wam_interface__),
      joint_position_publisher_(joint_position_publisher__) {
  wam_interface_.setPoseReferenceFrame("base_link");
  wam_interface_.setMaxVelocityScalingFactor(kMaxVelocityScalingFactor);
  wam_interface_.setGoalTolerance(kGoalTolerance);
  wam_interface_.startStateMonitor();
  first_publish_ = false;
  rt_velocity_status_ = false;
  first_rt_msg_ = true;
  trajectory_status_ = false;
  home_jp_.position = parseHomeData();
  home_jp_.velocity.resize(DOF);
  home_jp_.effort.resize(DOF);
  home_jp_.name.resize(DOF);
  home_jp_.header.stamp = ros::Time::now();
  for (int i = 0; i < (int)DOF; i++) {
    home_jp_.name.at(i) = "q" + std::to_string(i + 1);
    home_jp_.velocity.at(i) = 0;
    home_jp_.effort.at(i) = 0;
  }
  joint_position_publisher_.publish(home_jp_);
}

template <size_t DOF>
std::vector<double> Wam_Node<DOF>::parseHomeData() {
  std::ifstream file;
  if ((int)DOF == 7) {
      file.open(kZeroCalConfigPath7);
    } else {
    file.open(kZeroCalConfigPath4);
  }
  std::vector<double> home_jp;
  home_jp.resize(DOF);
  if (file.is_open()) {
    std::string line;
    getline(file, line);
    line.erase(0, 9); //remove "home = (" from the line
    line.erase(line.length() - 3, line.length() - 1); //remove " );" from the line
    std::transform(line.begin(), line.end(), line.begin(),
                   [](char ch) { return ch == ',' ? ' ' : ch; }); //replace commas with spaces
    const char *cur = line.c_str();
    const char *next = cur;
    for (int i = 0; i < (int)DOF; ++i) {
      home_jp[i] = strtod(cur, (char **)&next);
      if (cur == next) {
        std::cout << "Error reading zerocal.conf file!" << std::endl;
      } else {
        cur = next;
      }
    }
  } else {
    std::cout << "Could not open file" << std::endl;
  }
  return home_jp;
}

template <size_t DOF>
bool Wam_Node<DOF>::jointMoveCb(wam_srvs::JointMove::Request& request,
                   wam_srvs::JointMove::Response& response) {
  if (request.joint_state.position.size() != DOF) {
    ROS_ERROR("Commanded Joint State != DOF");
    response.response = false;
    return false;
  }
  wam_interface_.stop();  //stop any active trajectory
  ros::AsyncSpinner spinner(2);
  spinner.start();
  wam_interface_.setStartStateToCurrentState();
  wam_interface_.setMaxVelocityScalingFactor(kMaxVelocityScalingFactor);
  wam_interface_.setJointValueTarget(request.joint_state.position);
  moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
  bool success = (wam_interface_.plan(wam_plan) ==
                  moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success) {
    ROS_INFO_STREAM("Moving WAM to Joint Positions:\n" << request.joint_state);
    //execute plan in a non blocking manner. Allows for stopping trajectory by calling /wam/idle
    wam_interface_.asyncExecute(wam_plan);
    ROS_INFO("Plan Executed");
    response.response = true;
  } else {
    ROS_ERROR_STREAM("Could not move WAM to Joint Positions:\n" << request.joint_state);
    response.response = false;
  }
  spinner.stop();
  return true;
}

template <size_t DOF>
bool Wam_Node<DOF>::cartOrientationCb(wam_srvs::CartOrientationMove::Request& request,
                                 wam_srvs::CartOrientationMove::Response& response) {
  response.response = true;
  ros::AsyncSpinner spinner(2);
  spinner.start();
  wam_interface_.setStartStateToCurrentState();
  wam_interface_.setMaxVelocityScalingFactor(kMaxVelocityScalingFactor);
  wam_interface_.setOrientationTarget(request.orientation.x,request.orientation.y,request.orientation.z,request.orientation.w);
  moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
  bool success = (wam_interface_.plan(wam_plan) ==
                  moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success) {
    ROS_INFO_STREAM("Moving WAM to Cartesian Orientation: \n"
                    << request.orientation);
    wam_interface_.asyncExecute(wam_plan);  //execute plan in a non blocking manner. Allows for stopping trajectory
    response.response = true;
  } else {
    ROS_ERROR("Could not move WAM to Cartesian Orientation");
    response.response = false;
  }
  spinner.stop();
  return true;
}

template <size_t DOF>
bool Wam_Node<DOF>::cartPositionMoveCb(wam_srvs::CartPositionMove::Request& request,
                                wam_srvs::CartPositionMove::Response& response) {
  response.response = true;
  ros::AsyncSpinner spinner(2);
  spinner.start();
  wam_interface_.setStartStateToCurrentState();
  wam_interface_.setMaxVelocityScalingFactor(kMaxVelocityScalingFactor);
  wam_interface_.setPositionTarget(request.position.x, request.position.y, request.position.z);
  moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
  bool success = (wam_interface_.plan(wam_plan) ==
                  moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success) {
    ROS_INFO_STREAM("Moving WAM to Cartesian Position: \n" << request.position);
    //execute plan in a non blocking manner. Allows for stopping trajectory by calling /wam/idle
    wam_interface_.asyncExecute(wam_plan);
    response.response = true;
  } else {
    ROS_ERROR("Could not move WAM to Cartesian Position");
    response.response = false;
  }
  spinner.stop();
  return true;
}

template <size_t DOF>
bool Wam_Node<DOF>::cartPoseMoveCb(wam_srvs::CartPoseMove::Request& request,
                            wam_srvs::CartPoseMove::Response& response) {
  wam_interface_.stop();  //stop any active trajectory
  ros::AsyncSpinner spinner(2);
  spinner.start();
  wam_interface_.setStartStateToCurrentState();
  wam_interface_.setMaxVelocityScalingFactor(kMaxVelocityScalingFactor);
  wam_interface_.setPoseTarget(request.pose);
  moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
  bool success = (wam_interface_.plan(wam_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success) {
    ROS_INFO_STREAM("Moving WAM to Cartesian Pose: \n" << request.pose);
    //execute plan in a non blocking manner. Allows for stopping trajectory by calling /wam/idle
    wam_interface_.asyncExecute(wam_plan);
    response.response = true;
  } else {
    ROS_ERROR("Could not move WAM to Cartesian Pose");
    response.response = false;
  }
  spinner.stop();
  return true;
}

template <size_t DOF>
bool Wam_Node<DOF>::jointTrajectoryMoveCb(wam_srvs::JointTrajectoryMove::Request& request, wam_srvs::JointTrajectoryMove::Response& response) {
  wam_interface_.stop();  //stop any active trajectory
  ros::AsyncSpinner spinner(2);
  spinner.start();
  for (int i = 0; i < request.joint_trajectory.points.size(); i++) {
    if (request.joint_trajectory.points[i].positions.size() != DOF) {
      ROS_ERROR("Invalid Joint Trajectory command recieved. Joint States != DOF");
      response.response = false;
      return false;
    }
    wam_interface_.setStartStateToCurrentState();
    wam_interface_.setMaxVelocityScalingFactor(kMaxVelocityScalingFactor);
    wam_interface_.setJointValueTarget(request.joint_trajectory.points[i].positions);
    moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
    bool success = (wam_interface_.plan(wam_plan) ==
                    moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
      ROS_INFO_STREAM("Moving WAM to Joint Position: \n"
                      << request.joint_trajectory.points[i]);
      /* Execute plan in a blocking manner. Completes one
      trajectory point before going to the next */
      wam_interface_.execute(wam_plan); 
    } else {
      ROS_INFO_STREAM("Could not move WAM to Joint Position: \n"
                      << request.joint_trajectory.points[i]);
      ROS_ERROR("Aborting Trajectory");
      response.response = false;
      spinner.stop();
      return false;
    }
  }
  response.response = true;
  spinner.stop();
  return true;
}

template <size_t DOF>
bool Wam_Node<DOF>::randomMoveCb(std_srvs::Empty::Request& request,
                            std_srvs::Empty::Response& response) {
  wam_interface_.stop();  //stop any active trajectory
  ros::AsyncSpinner spinner(2);
  spinner.start();
  wam_interface_.setStartStateToCurrentState();
  wam_interface_.setMaxVelocityScalingFactor(kMaxVelocityScalingFactor);
  wam_interface_.setRandomTarget();
  moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
  bool success = (wam_interface_.plan(wam_plan) ==
                  moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success) {
    ROS_INFO("Moving WAM to Random Position");
    //execute plan in a non blocking manner. Allows for stopping trajectory by calling /wam/idle
    wam_interface_.asyncExecute(wam_plan);
  } else {
    ROS_ERROR("Could not move WAM to Random Position");
  }
  spinner.stop();
  return true;
}

template <size_t DOF>
bool Wam_Node<DOF>::bhandRandomMoveCb(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response) {
  bhand_interface_->stop();
  ros::AsyncSpinner spinner(2);
  spinner.start();
  bhand_interface_->setStartStateToCurrentState();
  bhand_interface_->setMaxVelocityScalingFactor(kMaxVelocityScalingFactor);
  bhand_interface_->setRandomTarget();
  moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
  bool success = (bhand_interface_->plan(wam_plan) ==
                  moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success) {
    ROS_INFO("Moving Barrett Hand to Random Position");
    bhand_interface_->asyncExecute(wam_plan);
  } else {
    ROS_ERROR("Could not move Barrett Hand to Random Position");
  }
  spinner.stop();
  return true;
}

template <size_t DOF>
bool Wam_Node<DOF>::idleCb(wam_srvs::Idle::Request& request,
                       wam_srvs::Idle::Response& response) {
  if (request.idle) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    rt_velocity_status_ = false;
    wam_interface_.stop(); //stop any trajectory execution, if one is active
    response.response = true;
    spinner.stop();
    return true;
  }
}

template <size_t DOF>
bool Wam_Node<DOF>::holdCartPositionCb(wam_srvs::HoldCartPosition::Request& request, wam_srvs::HoldCartPosition::Response& response) {
  wam_interface_.stop();  //stop any active trajectory
  if (request.hold) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    wam_interface_.setStartStateToCurrentState();
    wam_interface_.setMaxVelocityScalingFactor(kMaxVelocityScalingFactor);
    wam_interface_.setPositionTarget(current_tool_pose_.pose.position.x,
                                     current_tool_pose_.pose.position.y,
                                     current_tool_pose_.pose.position.z);
    moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
    bool success = (wam_interface_.plan(wam_plan) ==
                    moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
      ROS_INFO("Holding Cartesian Position");
      // execute plan in a non blocking manner. Allows for stopping trajectory
      // by calling /wam/idle
      wam_interface_.asyncExecute(wam_plan);
      response.response = true;
    } else {
      ROS_ERROR("Could not Hold Cartesian Position");
      response.response = false;
    }
    spinner.stop();
    return true;
  } else {
    ROS_INFO("Releasing Cartesian Position hold");
    response.response = true;
  }
}

template <size_t DOF>
bool Wam_Node<DOF>::holdCartPoseCb(wam_srvs::HoldCartPose::Request& request,
                                      wam_srvs::HoldCartPose::Response& response) {
  wam_interface_.stop();  //stop any active trajectory
  if (request.hold) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    wam_interface_.setStartStateToCurrentState();
    wam_interface_.setMaxVelocityScalingFactor(kMaxVelocityScalingFactor);
    wam_interface_.setPoseTarget(current_tool_pose_);
    moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
    bool success = (wam_interface_.plan(wam_plan) ==
                    moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
      ROS_INFO("Holding Cartesian Pose");
      //execute plan in a non blocking manner. Allows for stopping trajectory by calling /wam/idle
      wam_interface_.asyncExecute(wam_plan);
      response.response = true;
    } else {
      ROS_ERROR("Could not hold Cartesian Pose");
      response.response = false;
    }
    spinner.stop();
    return true;
  } else {
    ROS_INFO("Releasing Cartesian Pose hold");
    response.response = true;
  }
}

template <size_t DOF>
bool Wam_Node<DOF>::holdJointPositionCb(wam_srvs::HoldJointPosition::Request& request,
                            wam_srvs::HoldJointPosition::Response& response) {
  wam_interface_.stop();  //stop any active trajectory
  if (request.hold) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    wam_interface_.setStartStateToCurrentState();
    wam_interface_.setMaxVelocityScalingFactor(kMaxVelocityScalingFactor);
    wam_interface_.setJointValueTarget(current_joint_position_);
    moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
    bool success = (wam_interface_.plan(wam_plan) ==
                    moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
      ROS_INFO("Holding Joint Position");
      //execute plan in a non blocking manner. Allows for stopping trajectory by calling /wam/idle
      wam_interface_.asyncExecute(wam_plan);
      response.response = true;
    } else {
      ROS_ERROR("Could not hold Joint Position");
      response.response = false;
    }
    spinner.stop();
    return true;
  } else {
    ROS_INFO("Releasing Joint Position hold");
    response.response = true;
  }
}

template <size_t DOF>
bool Wam_Node<DOF>::holdCartOrientationCb(
    wam_srvs::HoldCartOrientation::Request& request,
    wam_srvs::HoldCartOrientation::Response& response) {
  wam_interface_.stop();  //stop any active trajectory
  if (request.hold) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    wam_interface_.setStartStateToCurrentState();
    wam_interface_.setMaxVelocityScalingFactor(kMaxVelocityScalingFactor);
    std::vector<double> current_rpy = wam_interface_.getCurrentRPY();
    wam_interface_.setRPYTarget(current_rpy[0], current_rpy[1], current_rpy[2]);
    moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
    bool success = (wam_interface_.plan(wam_plan) ==
                    moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
      ROS_INFO("Holding Cartesian Orientation");
      //execute plan in a non blocking manner. Allows for stopping trajectory by calling /wam/idle
      wam_interface_.asyncExecute(wam_plan);
      response.response = true;
    } else {
      ROS_ERROR("Could not hold Cartesian Orientation");
      response.response = false;
    }
    spinner.stop();
    return true;
  } else {
    ROS_INFO("Releasing Cartesian Orientation hold");
    response.response = true;
  }
}

template <size_t DOF>                              
bool Wam_Node<DOF>::gravityCompensateCb(wam_srvs::GravityCompensate::Request& request,
                     wam_srvs::GravityCompensate::Response& response) {
  if (request.gravity_compensate) {
    ROS_INFO("Gravity Compensation turned on");
    response.response = true;
  } else {
    ROS_INFO("Gravity Compensation turned off");
    response.response = true;
  }
}

template <size_t DOF>                     
bool Wam_Node<DOF>::moveHomeCb(wam_srvs::MoveToHome::Request& request,
                  wam_srvs::MoveToHome::Response& response) {
  wam_interface_.stop();  //stop any active trajectory
  if (request.move_home) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    wam_interface_.setStartStateToCurrentState();
    wam_interface_.setMaxVelocityScalingFactor(kMaxVelocityScalingFactor);
    wam_interface_.setJointValueTarget(home_jp_);
    moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
    bool success = (wam_interface_.plan(wam_plan) ==
                    moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
      ROS_INFO("Moving WAM Home");
      //execute plan in a non blocking manner. Allows for stopping trajectory by calling /wam/idle
      wam_interface_.asyncExecute(wam_plan);
      response.response = true;
    } else {
      ROS_ERROR("Could not move WAM Home");
      response.response = false;
    }
    spinner.stop();
    return true;
  }
}

template <size_t DOF>
bool Wam_Node<DOF>::setVelocityLimitCb(wam_srvs::VelocityLimit::Request& request, wam_srvs::VelocityLimit::Response& response) {
  ros::AsyncSpinner spinner(1);
  spinner.start();
  ROS_INFO("Setting WAM Velocity Limit");
  /** Max velocity limit in SRDF files is 10rad/s. Set kMaxVelocityScalingFactor
   *  such that kMaxVelocity*kMaxVelocityScalingFactor = request.velocity_limit
  */
  kMaxVelocityScalingFactor = (request.velocity_limit)/kMaxVelocity;
  wam_interface_.setMaxVelocityScalingFactor(kMaxVelocityScalingFactor);
  spinner.stop();
}

/* Returns Tool Velocity.
   Tool Velocity = (current_tool_position_-previous_tool_position_)/(current_velocity_pub_time_-previous_velocity_pub_time_) */
template <size_t DOF>
geometry_msgs::Twist Wam_Node<DOF>::calcToolVelocity() {
  geometry_msgs::Twist tool_velocity;
  tool_velocity.linear.x = (current_tool_position_.x - previous_tool_position_.x) /
                          (current_velocity_pub_time_.toSec() - previous_velocity_pub_time_.toSec());
  tool_velocity.linear.y = (current_tool_position_.y - previous_tool_position_.y) /
                          (current_velocity_pub_time_.toSec() - previous_velocity_pub_time_.toSec());
  tool_velocity.linear.z = (current_tool_position_.z - previous_tool_position_.z) /
                          (current_velocity_pub_time_.toSec() - previous_velocity_pub_time_.toSec());
  tool_velocity.angular.x = (current_tool_rpy_.at(0) - previous_tool_rpy_.at(0)) /
                           (current_velocity_pub_time_.toSec() - previous_velocity_pub_time_.toSec());
  tool_velocity.angular.y = (current_tool_rpy_.at(1) - previous_tool_rpy_.at(1)) /
                           (current_velocity_pub_time_.toSec() - previous_velocity_pub_time_.toSec());
  tool_velocity.angular.z = (current_tool_rpy_.at(2) - previous_tool_rpy_.at(2)) /
                           (current_velocity_pub_time_.toSec() - previous_velocity_pub_time_.toSec());
  return tool_velocity;
}

/** Returns Joint Velocity. 
 * Joint Velocity = (current_joint_position_-previous_joint_position_)/(current_velocity_pub_time_-previous_velocity_pub_time_)
 * Also checks if joint velocity limit is exceeded*/
template <size_t DOF>
sensor_msgs::JointState Wam_Node<DOF>::calcJointVelocity() {
  sensor_msgs::JointState joint_velocity;
  joint_velocity.velocity.resize(DOF);
  int no_zeros = 0; //check how many joint velocities are 0. If all are 0, then set trajectory_status_ to false.
  for (int i = 0; i < (int)DOF; i++) {
    joint_velocity.velocity.at(i) =
        (current_joint_position_.position.at(i) - previous_joint_position_.position.at(i)) /
        (current_velocity_pub_time_.toSec() - previous_velocity_pub_time_.toSec());
    /* Check if joint Velocity is greater than limit * 0.1. If true, throw error */
    if (joint_velocity.velocity.at(i) > ((kMaxVelocityScalingFactor * kMaxVelocity) + 0.1)) {
      ROS_ERROR("Velocity Limit reached");
    } 
    if (joint_velocity.velocity.at(i) == 0) {
      no_zeros = no_zeros + 1;
    }
  }
  if (no_zeros == DOF) {
    trajectory_status_ = false;
  } else {
    trajectory_status_ = true;
  }
  return joint_velocity;
}

template <size_t DOF>
void Wam_Node<DOF>::publishWAM() {
  ros::AsyncSpinner spinner(1);
  spinner.start();
  current_tool_pose_ = wam_interface_.getCurrentPose();
  tool_pose_publisher_.publish(current_tool_pose_);

  /*start with velocities at 0, and update previous tool and joint positions and publish times.*/
  if (!first_publish_) {
    first_publish_ = true;
    previous_velocity_pub_time_ = ros::Time::now();
    previous_joint_position_ = current_joint_position_;
    previous_tool_position_ = current_tool_pose_.pose.position;
    previous_tool_rpy_ = wam_interface_.getCurrentRPY();
    sensor_msgs::JointState wam_velocity;
    wam_velocity.velocity.resize(DOF);
    for (int i = 0; i < (int)DOF; i++) {
      wam_velocity.velocity.at(i) = 0;
    }
    tool_velocity_.linear.x = 0;
    tool_velocity_.linear.y = 0;
    tool_velocity_.linear.z = 0;
    tool_velocity_.angular.x = 0;
    tool_velocity_.angular.y = 0;
    tool_velocity_.angular.z = 0;
    tool_velocity_publisher_.publish(tool_velocity_);
  } else {
    current_velocity_pub_time_ = ros::Time::now();
    current_tool_position_ = current_tool_pose_.pose.position;
    current_tool_rpy_ = wam_interface_.getCurrentRPY();
    tool_velocity_publisher_.publish(calcToolVelocity());
    joint_velocity_publisher_.publish(calcJointVelocity());
    previous_velocity_pub_time_ = current_velocity_pub_time_;
    previous_tool_position_ = current_tool_position_;
    previous_joint_position_ = current_joint_position_;
    previous_tool_rpy_ = current_tool_rpy_;
    std_msgs::Bool trajectory_status_msg;
    trajectory_status_msg.data = trajectory_status_;
    trajectory_status_publisher_.publish(trajectory_status_msg);
  }
  spinner.stop();
}

template <size_t DOF>
void Wam_Node<DOF>::currentJointPositionCb(const sensor_msgs::JointState::ConstPtr& msg) {
    current_joint_position_ = *msg;
}

template <size_t DOF>
void Wam_Node<DOF>::rtJointPositionCb(const wam_msgs::RTJointPositions::ConstPtr& msg) {
  sensor_msgs::JointState joint_position_msg;
  if (msg->joint_states.size() != DOF) {
    ROS_ERROR("Invalid number of Joint Positions received. Please enter %lu Joint Positions", DOF);
    return;
  } else {
    joint_position_msg.position.resize(DOF);
    joint_position_msg.velocity.resize(DOF);
    joint_position_msg.effort.resize(DOF);
    joint_position_msg.name.resize(DOF);
    joint_position_msg.header.stamp = ros::Time::now();
    for (int i = 0; i < msg->joint_states.size(); i++){
      joint_position_msg.name.at(i) = "q" + std::to_string(i+1);
      joint_position_msg.position.at(i) = msg->joint_states.at(i);
      joint_position_msg.velocity.at(i) = 0;
      joint_position_msg.effort.at(i) = 0;
    }
    joint_position_publisher_.publish(joint_position_msg);
  } 
}

template <size_t DOF>
void Wam_Node<DOF>::rtCartPositionCb(const wam_msgs::RTCartPosition::ConstPtr& msg) {
  wam_state_->setJointGroupPositions("wam", current_joint_position_.position);
  wam_state_->update(); //update all link transforms
  geometry_msgs::Pose goal_pose;
  goal_pose.position = msg->point;
  goal_pose.orientation = current_tool_pose_.pose.orientation;
  wam_state_->setFromIK(
      wam_state_->getJointModelGroup("wam"),
      goal_pose);
  sensor_msgs::JointState jp_msg;
  jp_msg.position.resize(DOF);
  jp_msg.velocity.resize(DOF);
  jp_msg.effort.resize(DOF);
  jp_msg.name.resize(DOF);
  wam_state_->copyJointGroupPositions("wam", jp_msg.position);
  for (int i = 0; i < (int)DOF; i++) {
    jp_msg.name.at(i) = "q" + std::to_string(i + 1);
    jp_msg.velocity.at(i) = 0;
    jp_msg.effort.at(i) = 0;
  }
  joint_position_publisher_.publish(jp_msg);
}

template <size_t DOF>
void Wam_Node<DOF>::rtCartOrientationCb(const wam_msgs::RTCartOrientation::ConstPtr& msg) {
  wam_state_->setJointGroupPositions("wam", current_joint_position_.position);
  wam_state_->update(); //update all link transforms
  geometry_msgs::Pose goal_pose;
  goal_pose.position = current_tool_pose_.pose.position;
  goal_pose.orientation = msg->orientation;
  wam_state_->setFromIK(
      wam_state_->getJointModelGroup("wam"),
      goal_pose);
  sensor_msgs::JointState jp_msg;
  jp_msg.position.resize(DOF);
  jp_msg.velocity.resize(DOF);
  jp_msg.effort.resize(DOF);
  jp_msg.name.resize(DOF);
  wam_state_->copyJointGroupPositions("wam", jp_msg.position);
  for (int i = 0; i < (int)DOF; i++) {
    jp_msg.name.at(i) = "q" + std::to_string(i + 1);
    jp_msg.velocity.at(i) = 0;
    jp_msg.effort.at(i) = 0;
  }
  joint_position_publisher_.publish(jp_msg);
}

template <size_t DOF>
void Wam_Node<DOF>::rtCartPoseCb(const wam_msgs::RTCartPose::ConstPtr& msg) {
  wam_state_->setJointGroupPositions("wam", current_joint_position_.position);
  wam_state_->update(); //update all link transforms
  geometry_msgs::Pose goal_pose;
  goal_pose.position = msg->point;
  goal_pose.orientation = msg->orientation;
  wam_state_->setFromIK(
      wam_state_->getJointModelGroup("wam"),
      goal_pose);
  sensor_msgs::JointState jp_msg;
  jp_msg.position.resize(DOF);
  jp_msg.velocity.resize(DOF);
  jp_msg.effort.resize(DOF);
  jp_msg.name.resize(DOF);
  wam_state_->copyJointGroupPositions("wam", jp_msg.position);
  for (int i = 0; i < (int)DOF; i++) {
    jp_msg.name.at(i) = "q" + std::to_string(i + 1);
    jp_msg.velocity.at(i) = 0;
    jp_msg.effort.at(i) = 0;
  }
  joint_position_publisher_.publish(jp_msg);
}

/** Updates Joint Positions based on Joint Velocity, for kRtTimeout_s time. 
 *  Publishes joint positions at kPublishFrequency. 
 *  no_points = (kPublishFrequency * rt_trajectory_duration_).
 *  Joint Position messages are published no_points times, or until update_rt_ is set to true.
 *  goal_jp = current_joint_position_ + (rt_goal_velocity_ * rt_trajectory_duration_)
 *  step_size = (goal_jp - current_joint_position_) / no_points.
 *  timestep = 1/kPublishFrequency
 *  At each timestep, current joint position is increased by step_size, and no_points is reduced by 1.
 */
template <size_t DOF>
void Wam_Node<DOF>::jointVelocityThreadCb() {
  update_rt_ = true;
  while (update_rt_) {
    update_rt_ = false; //only executes while loop once, unless user sets update_rt_ to update goal values
    rt_velocity_status_ = true; //set to false if /wam/idle called
    sensor_msgs::JointState goal_jp;
    sensor_msgs::JointState jp_msg;
    goal_jp.position.resize(DOF);
    jp_msg.position.resize(DOF);
    jp_msg.velocity.resize(DOF);
    jp_msg.effort.resize(DOF);
    jp_msg.name.resize(DOF);
    std::vector<double> step_size;
    int no_points = kPublishFrequency * rt_trajectory_duration_;
    ros::Rate loop_rate(kPublishFrequency);
    for (int i = 0; i < (int)DOF; i++) {
      goal_jp.position.at(i) = current_joint_position_.position.at(i) + (rt_goal_velocity_.at(i) * rt_trajectory_duration_);
      step_size.push_back((goal_jp.position.at(i) - current_joint_position_.position.at(i)) / no_points);
    }
    jp_msg = current_joint_position_;
    while (rt_velocity_status_ && no_points != 0) {
      if (update_rt_){
        break;
      }
      for (int i = 0; i < (int)DOF; i++) {
        jp_msg.name.at(i) = "q" + std::to_string(i + 1);
        jp_msg.velocity.at(i) = 0;
        jp_msg.effort.at(i) = 0;
        jp_msg.position.at(i) = jp_msg.position.at(i) + step_size.at(i);
      }
      joint_position_publisher_.publish(jp_msg);
      loop_rate.sleep();
      no_points = no_points - 1;
    }
  }
  first_rt_msg_ = true;
}

template <size_t DOF>
void Wam_Node<DOF>::rtJointVelocityCb(const wam_msgs::RTJointVelocities::ConstPtr& msg) {
  if (msg->velocities.size() != (int)DOF) {
    ROS_ERROR("Invalid Joint Velocity command. Please enter %lu Joint Velocities.",DOF);
    return;
  }
  if (first_rt_msg_) {
    first_rt_msg_ = false;
    rt_trajectory_duration_ = kRtTimeout_s;
    rt_goal_velocity_ = msg->velocities;
    std::thread jointVelocityThread(&Wam_Node::jointVelocityThreadCb,this);
    jointVelocityThread.detach();
  } else {
    update_rt_ = true;
    rt_goal_velocity_ = msg->velocities;
  }
}

/** Converts Linear and Angular Velocity to Joint Velocity using a pseudoinverse of current jacobian
 * qdot = pseudoinverse(jacobian) * goal_twist.
*/
template <size_t DOF>
void Wam_Node<DOF>::rtLinearAngularVelocityCb( 
    const wam_msgs::RTLinearandAngularVelocity::ConstPtr& msg) {
  if (first_rt_msg_) {
    first_rt_msg_ = false;
    rt_trajectory_duration_ = kRtTimeout_s;
    wam_state_->setJointGroupPositions ("wam", current_joint_position_.position);
    wam_state_->update(); //update all link transforms
    Eigen::MatrixXd wam_jacobian(6,DOF);
    wam_jacobian = wam_state_->getJacobian(wam_state_->getJointModelGroup("wam"));
    Eigen::VectorXd qdot(DOF);
    Eigen::VectorXd goal_twist(6);
    //convert direction and magnitude to a vector
    goal_twist(0) = msg->linear_velocity_direction[0] * msg->linear_velocity_magnitude;
    goal_twist(1) = msg->linear_velocity_direction[1] * msg->linear_velocity_magnitude;
    goal_twist(2) = msg->linear_velocity_direction[2] * msg->linear_velocity_magnitude;
    goal_twist(3) = msg->angular_velocity_direction[0] * msg->angular_velocity_magnitude;
    goal_twist(4) = msg->angular_velocity_direction[1] * msg->angular_velocity_magnitude;
    goal_twist(5) = msg->angular_velocity_direction[2] * msg->angular_velocity_magnitude;
    //convert velocity vector to joint velocity
    Eigen::MatrixXd wam_jacobian_pinv = wam_jacobian.completeOrthogonalDecomposition().pseudoInverse();
    qdot = wam_jacobian_pinv * goal_twist;
    for (int i = 0; i < (int)DOF; i++) {
      rt_goal_velocity_.push_back(qdot(i));
    }
    std::thread jointVelocityThread(&Wam_Node::jointVelocityThreadCb,this);
    jointVelocityThread.detach();
  } else {
    update_rt_ = true;
    wam_state_->setJointGroupPositions ("wam", current_joint_position_.position);
    wam_state_->update(); //update all link transforms
    Eigen::MatrixXd wam_jacobian(6,DOF);
    wam_jacobian = wam_state_->getJacobian(wam_state_->getJointModelGroup("wam"));
    Eigen::VectorXd qdot(DOF);
    Eigen::VectorXd goal_twist(6);
    //convert direction and magnitude to a vector
    goal_twist(0) = msg->linear_velocity_direction[0] * msg->linear_velocity_magnitude;
    goal_twist(1) = msg->linear_velocity_direction[1] * msg->linear_velocity_magnitude;
    goal_twist(2) = msg->linear_velocity_direction[2] * msg->linear_velocity_magnitude;
    goal_twist(3) = msg->angular_velocity_direction[0] * msg->angular_velocity_magnitude;
    goal_twist(4) = msg->angular_velocity_direction[1] * msg->angular_velocity_magnitude;
    goal_twist(5) = msg->angular_velocity_direction[2] * msg->angular_velocity_magnitude;
    //convert velocity vector to joint velocity
    Eigen::MatrixXd wam_jacobian_pinv = wam_jacobian.completeOrthogonalDecomposition().pseudoInverse();
    qdot = wam_jacobian_pinv * goal_twist;
    for (int i = 0; i < (int)DOF; i++) {
      rt_goal_velocity_.at(i) = qdot(i);
    }
  }
}

/** Converts Angular Velocity to Joint Velocity using a pseudoinverse of current jacobian
 * qdot = pseudoinverse(jacobian) * goal_twist.
*/
template <size_t DOF>
void Wam_Node<DOF>::rtAngularVelocityCb(const wam_msgs::RTAngularVelocity::ConstPtr& msg) {
  if (first_rt_msg_) {
    first_rt_msg_ = false;
    rt_trajectory_duration_ = kRtTimeout_s;
    wam_state_->setJointGroupPositions ("wam", current_joint_position_.position);
    wam_state_->update(); //update all link transforms
    Eigen::MatrixXd wam_jacobian(6,DOF);
    wam_jacobian = wam_state_->getJacobian(wam_state_->getJointModelGroup("wam"));
    Eigen::VectorXd qdot(DOF);
    Eigen::VectorXd goal_twist(6);
    //convert direction and magnitude to a vector
    goal_twist(0) = 0;
    goal_twist(1) = 0;
    goal_twist(2) = 0;
    goal_twist(3) = msg->direction[0] * msg->magnitude;
    goal_twist(4) = msg->direction[1] * msg->magnitude;
    goal_twist(5) = msg->direction[2] * msg->magnitude;
    //convert velocity vector to joint velocity
    Eigen::MatrixXd wam_jacobian_pinv = wam_jacobian.completeOrthogonalDecomposition().pseudoInverse();
    qdot = wam_jacobian_pinv * goal_twist;
    for (int i = 0; i < (int)DOF; i++) {
      rt_goal_velocity_.push_back(qdot(i));
    }
    std::thread jointVelocityThread(&Wam_Node::jointVelocityThreadCb,this);
    jointVelocityThread.detach();
  } else {
    update_rt_ = true;
    wam_state_->setJointGroupPositions ("wam", current_joint_position_.position);
    wam_state_->update(); //update all link transforms
    Eigen::MatrixXd wam_jacobian(6,DOF);
    wam_jacobian = wam_state_->getJacobian(wam_state_->getJointModelGroup("wam"));
    Eigen::VectorXd qdot(DOF);
    Eigen::VectorXd goal_twist(6);
    //convert direction and magnitude to a vector
    goal_twist(0) = 0;
    goal_twist(1) = 0;
    goal_twist(2) = 0;
    goal_twist(3) = msg->direction[0] * msg->magnitude;
    goal_twist(4) = msg->direction[1] * msg->magnitude;
    goal_twist(5) = msg->direction[2] * msg->magnitude;
    //convert velocity vector to joint velocity
    Eigen::MatrixXd wam_jacobian_pinv = wam_jacobian.completeOrthogonalDecomposition().pseudoInverse();
    qdot = wam_jacobian_pinv * goal_twist;
    for (int i = 0; i < (int)DOF; i++) {
      rt_goal_velocity_.at(i) = qdot(i);
    }
  }
}

/** Converts Linear Velocity to Joint Velocity using a pseudoinverse of current jacobian.
 * qdot = pseudoinverse(jacobian) * goal_twist.
*/
template <size_t DOF>
void Wam_Node<DOF>::rtLinearVelocityCb(const wam_msgs::RTLinearVelocity::ConstPtr& msg) {
  if (first_rt_msg_) {
    first_rt_msg_ = false;
    rt_trajectory_duration_ = kRtTimeout_s;
    wam_state_->setJointGroupPositions ("wam", current_joint_position_.position);
    wam_state_->update(); //update all link transforms 
    Eigen::MatrixXd wam_jacobian(6,DOF);
    wam_jacobian = wam_state_->getJacobian(wam_state_->getJointModelGroup("wam"));
    Eigen::VectorXd qdot(DOF);
    Eigen::VectorXd goal_twist(6);
    //convert direction and magnitude to a vector
    goal_twist(0) = msg->direction[0] * msg->magnitude;
    goal_twist(1) = msg->direction[1] * msg->magnitude;
    goal_twist(2) = msg->direction[2] * msg->magnitude;
    goal_twist(3) = 0;
    goal_twist(4) = 0;
    goal_twist(5) = 0;
    //convert velocity vector to joint velocity
    Eigen::MatrixXd wam_jacobian_pinv = wam_jacobian.completeOrthogonalDecomposition().pseudoInverse();
    qdot = wam_jacobian_pinv * goal_twist;
    for (int i = 0; i < (int)DOF; i++) {
      rt_goal_velocity_.push_back(qdot(i));
    }
    std::thread jointVelocityThread(&Wam_Node::jointVelocityThreadCb,this);
    jointVelocityThread.detach();
  } else {
    update_rt_ = true;
    wam_state_->setJointGroupPositions ("wam", current_joint_position_.position);
    wam_state_->update(); //update all link transforms
    Eigen::MatrixXd wam_jacobian(6,DOF);
    wam_jacobian = wam_state_->getJacobian(wam_state_->getJointModelGroup("wam"));
    Eigen::VectorXd qdot(DOF);
    Eigen::VectorXd goal_twist(6);
    goal_twist(0) = msg->direction[0] * msg->magnitude;
    goal_twist(1) = msg->direction[1] * msg->magnitude;
    goal_twist(2) = msg->direction[2] * msg->magnitude;
    goal_twist(3) = 0;
    goal_twist(4) = 0;
    goal_twist(5) = 0;
    //convert velocity vector to joint velocity
    Eigen::MatrixXd wam_jacobian_pinv = wam_jacobian.completeOrthogonalDecomposition().pseudoInverse();
    qdot = wam_jacobian_pinv * goal_twist;
    for (int i = 0; i < (int)DOF; i++) {
      rt_goal_velocity_.at(i) = qdot(i);
    }
  }
}
#endif //SRC_WAM_MOVEIT_NODE_SRC_WAM_MOVEIT_NODE_
