#include <iostream>
#include <ros/ros.h>
#include <memory>
#include <fstream>
#include <algorithm>
#include <thread>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <Eigen/LU>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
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

double goal_tolerance = 0.01; //defines goal tolerance for moveit control
double max_velocity_scaling_factor = 0.1;  //Set a scaling factor for optionally reducing the maximum joint velocity in moveit
const char zeroCalConfig4[] = "/etc/barrett/calibration_data/wam4/zerocal.conf";
const char zeroCalConfig7w[] = "/etc/barrett/calibration_data/wam7w/zerocal.conf";
double RT_TIMEOUT = 0.5; //timeout for realtime messages
const double pubFREQ = 250;

template <size_t DOF>
class Wam_Node {
 private:
  moveit::planning_interface::MoveGroupInterface& wam_interface;
  moveit::planning_interface::MoveGroupInterface& bhand_interface;
  std::vector<double> parseHomeData();
  geometry_msgs::Pose msg;
  sensor_msgs::JointState jp;
  geometry_msgs::Twist toolVelocity;
  geometry_msgs::PoseStamped curPose;
  ros::Time prevVelPubTime, curVelPubTime;
  std::vector<double> curToolRPY, prevToolRPY, curJointVelocity, prevJointVelocity;
  geometry_msgs::Point curToolPosition, prevToolPosition;
  bool firstPublish;
  sensor_msgs::JointState curJP;
  bool isTrajActive, moveToStatus;
  bool firstRTmsg;
  bool trajStatus;
  std::vector<double> RTGoalVelocity;
  double RTTrajTime;
  int RTPubFrequency;
  bool updateRT;
 public:
  robot_state::RobotStatePtr wamState;
  ros::Publisher wam_tool_pose_pub;
  ros::Publisher wam_tool_velocity_pub;
  ros::Publisher wam_joint_velocity_pub;
  ros::Publisher wam_joint_position_pub;
  ros::Publisher trajStatusPublisher;
  void jp_sub_cb(const sensor_msgs::JointState::ConstPtr& jp);
  //service callbacks
  bool joint_move_cb(wam_srvs::JointMove::Request& req, wam_srvs::JointMove::Response& res);
  bool cart_ortn_move_cb(wam_srvs::CartOrientationMove::Request& req, wam_srvs::CartOrientationMove::Response& res);
  bool cart_pos_move_cb(wam_srvs::CartPositionMove::Request& req, wam_srvs::CartPositionMove::Response& res);
  bool pose_move_cb(wam_srvs::CartPoseMove::Request& req, wam_srvs::CartPoseMove::Response& res);
  bool rand_move_cb(std_srvs::Empty::Request& req, std_srvs::Empty::Response& res);
  bool bhand_rand_move_cb(std_srvs::Empty::Request& req, std_srvs::Empty::Response& res);
  bool idle_cb(wam_srvs::Idle::Request& req, wam_srvs::Idle::Response& res);
  bool joint_traj_cb(wam_srvs::JointTrajectoryMove::Request& req, wam_srvs::JointTrajectoryMove::Response& res);
  bool hold_cart_position_cb(wam_srvs::HoldCartPosition::Request& req, wam_srvs::HoldCartPosition::Response& res);
  bool hold_cart_pose_cb(wam_srvs::HoldCartPose::Request& req, wam_srvs::HoldCartPose::Response& res);
  bool hold_joint_position_cb(wam_srvs::HoldJointPosition::Request& req, wam_srvs::HoldJointPosition::Response& res);
  bool hold_cart_orientation_cb(wam_srvs::HoldCartOrientation::Request& req, wam_srvs::HoldCartOrientation::Response& res);
  bool gravity_comp_cb(wam_srvs::GravityCompensate::Request& req, wam_srvs::GravityCompensate::Response& res);
  bool move_home_cb(wam_srvs::MoveToHome::Request& req, wam_srvs::MoveToHome::Response& res);
  bool velocity_limit_cb(wam_srvs::VelocityLimit::Request& req, wam_srvs::VelocityLimit::Response& res);
  //Subscriber callbacks
  void rt_joint_position_cb(const wam_msgs::RTJointPositions::ConstPtr& msg);
  void rt_linear_angular_velocity_cb(const wam_msgs::RTLinearandAngularVelocity::ConstPtr& msg);
  void rt_angular_velocity_cb(const wam_msgs::RTAngularVelocity::ConstPtr& msg);
  void rt_linear_velocity_cb(const wam_msgs::RTLinearVelocity::ConstPtr& msg);
  void rt_cart_position_cb(const wam_msgs::RTCartPosition::ConstPtr& msg);
  void rt_cart_orientation_cb(const wam_msgs::RTCartOrientation::ConstPtr& msg);
  void rt_cart_pose_cb(const wam_msgs::RTCartPose::ConstPtr& msg);
  void rt_joint_velocity_cb(const wam_msgs::RTJointVelocities::ConstPtr& msg);
  void cur_joint_pos_cb(const sensor_msgs::JointState::ConstPtr& msg);
  void moveToThreadCB();
  // Function to Publish messages
  geometry_msgs::Twist calcToolVelocity(geometry_msgs::Point curToolPosition,
                                    geometry_msgs::Point prevToolPosition,
                                    std::vector<double> curToolRPY,
                                    std::vector<double> prevToolRPY,
                                    ros::Time curVelPubTime,
                                    ros::Time prevVelPubTime);
  void publishWAM();
  sensor_msgs::JointState calcJointVelocity(std::vector<double> curJointVelocity, std::vector<double> prevJointVelocity, ros::Time curVelPubTime, ros::Time prevVelPubTime);
  void EvenTrajTime(moveit::planning_interface::MoveGroupInterface::Plan *wam_plan, double endTime);

  Wam_Node(moveit::planning_interface::MoveGroupInterface& wam_interface_,
           moveit::planning_interface::MoveGroupInterface& bhand_interface_,
               ros::Publisher wam_joint_position_pub_)
: wam_interface(wam_interface_), bhand_interface(bhand_interface_), 
        wam_joint_position_pub(wam_joint_position_pub_) {
    wam_interface.setPoseReferenceFrame("base_link");
    wam_interface.setMaxVelocityScalingFactor(max_velocity_scaling_factor);
    wam_interface.setGoalTolerance(goal_tolerance);
    wam_interface.startStateMonitor();
    firstPublish = true;
    sensor_msgs::JointState homeJP;
    isTrajActive = moveToStatus = false;
    firstRTmsg = true;
    trajStatus = false;
    std::vector<double> homeJP_ = parseHomeData();
    homeJP.position.resize(DOF);
    homeJP.velocity.resize(DOF);
    homeJP.effort.resize(DOF);
    homeJP.name.resize(DOF);
    homeJP.header.stamp = ros::Time::now();
    for (int i = 0; i < (int)DOF; i++){
      homeJP.name.at(i) = "q" + std::to_string(i+1);
      homeJP.position.at(i) = homeJP_.at(i);
      homeJP.velocity.at(i) = 0;
      homeJP.effort.at(i) = 0;
    }
    wam_joint_position_pub.publish(homeJP);
  }
};

template <size_t DOF>
std::vector<double> Wam_Node<DOF>::parseHomeData() {
  std::ifstream file;
  if ((int)DOF == 7) {
      file.open(zeroCalConfig7w);
    } else {
    file.open(zeroCalConfig4);
  }
  std::vector<double> jpHome;
  jpHome.resize(DOF);
  if (file.is_open()) {
    std::string line;
    getline(file, line);
    line.erase(0, 9);
    line.erase(line.length() - 3, line.length() - 1);
    std::transform(line.begin(), line.end(), line.begin(),
                   [](char ch) { return ch == ',' ? ' ' : ch; });
    const char *cur = line.c_str();
    const char *next = cur;
    for (int i = 0; i < (int)DOF; ++i) {
      jpHome[i] = strtod(cur, (char **)&next);
      if (cur == next) {
        std::cout << "Error reading zerocal.conf file!" << std::endl;
      } else {
        cur = next;
      }
    }
  } else {
    std::cout << "Could not open file" << std::endl;
  }
  return jpHome;
}

template <size_t DOF>
void Wam_Node<DOF>::EvenTrajTime(moveit::planning_interface::MoveGroupInterface::Plan *wam_plan, double endTime) {
  moveit_msgs::RobotTrajectory traj = wam_plan->trajectory_;
  double timeSteps = endTime/traj.joint_trajectory.points.size();
  for (int i = 0; i < traj.joint_trajectory.points.size(); i++) {
    wam_plan->trajectory_.joint_trajectory.points.at(i).time_from_start = ros::Duration((timeSteps * i));
  }
}

template <size_t DOF>
bool Wam_Node<DOF>::joint_move_cb(wam_srvs::JointMove::Request& req,
                   wam_srvs::JointMove::Response& res) {
  if (req.joint_state.position.size() != DOF) {
    ROS_ERROR("Commanded Joint State != DOF");
    res.response = false;
    return false;
  }
  wam_interface.stop();
  ros::AsyncSpinner spinner(2);
  spinner.start();
  wam_interface.setStartStateToCurrentState();
  wam_interface.setMaxVelocityScalingFactor(max_velocity_scaling_factor);
  wam_interface.setJointValueTarget(req.joint_state.position);
  moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
  bool success = (wam_interface.plan(wam_plan) ==
                  moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success) {
    ROS_INFO_STREAM("Moving WAM to Joint Positions:\n" << req.joint_state);
    wam_interface.asyncExecute(wam_plan);  //execute plan in a non blocking manner. Allows for stopping trajectory
    ROS_INFO("Plan Executed");
    res.response = true;
  } else {
    ROS_ERROR_STREAM("Could not move WAM to Joint Positions:\n" << req.joint_state);
    res.response = false;
  }
  spinner.stop();
  return true;
}

template <size_t DOF>
bool Wam_Node<DOF>::cart_ortn_move_cb(wam_srvs::CartOrientationMove::Request& req,
                                 wam_srvs::CartOrientationMove::Response& res) {
  res.response = true;
  ros::AsyncSpinner spinner(2);
  spinner.start();
  wam_interface.setStartStateToCurrentState();
  wam_interface.setMaxVelocityScalingFactor(max_velocity_scaling_factor);
  wam_interface.setOrientationTarget(req.orientation.x,req.orientation.y,req.orientation.z,req.orientation.w);
  moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
  bool success = (wam_interface.plan(wam_plan) ==
                  moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success) {
    ROS_INFO_STREAM("Moving WAM to Cartesian Orientation: \n"
                    << req.orientation);
    wam_interface.asyncExecute(wam_plan);  //execute plan in a non blocking manner. Allows for stopping trajectory
    res.response = true;
  } else {
    ROS_ERROR("Could not move WAM to Cartesian Orientation");
    res.response = false;
  }
  spinner.stop();
  return true;
}

template <size_t DOF>
bool Wam_Node<DOF>::cart_pos_move_cb(wam_srvs::CartPositionMove::Request& req,
                                wam_srvs::CartPositionMove::Response& res) {
  res.response = true;
  ros::AsyncSpinner spinner(2);
  spinner.start();
  wam_interface.setStartStateToCurrentState();
  wam_interface.setMaxVelocityScalingFactor(max_velocity_scaling_factor);
  wam_interface.setPositionTarget(req.position.x, req.position.y, req.position.z);
  moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
  bool success = (wam_interface.plan(wam_plan) ==
                  moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success) {
    ROS_INFO_STREAM("Moving WAM to Cartesian Position: \n" << req.position);
    wam_interface.asyncExecute(wam_plan);  // execute plan in a non blocking manner. Allows for stopping trajectory
    res.response = true;
  } else {
    ROS_ERROR("Could not move WAM to Cartesian Position");
    res.response = false;
  }
  spinner.stop();
  return true;
}

template <size_t DOF>
bool Wam_Node<DOF>::pose_move_cb(wam_srvs::CartPoseMove::Request& req,
                            wam_srvs::CartPoseMove::Response& res) {
  wam_interface.stop();
  ros::AsyncSpinner spinner(2);
  spinner.start();
  wam_interface.setStartStateToCurrentState();
  wam_interface.setMaxVelocityScalingFactor(max_velocity_scaling_factor);
  wam_interface.setPoseTarget(req.pose);
  moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
  bool success = (wam_interface.plan(wam_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success) {
    ROS_INFO_STREAM("Moving WAM to Cartesian Pose: \n" << req.pose);
    wam_interface.asyncExecute(wam_plan);  //execute plan in a non blocking manner. Allows for stopping trajectory
    res.response = true;
  } else {
    ROS_ERROR("Could not move WAM to Cartesian Pose");
    res.response = false;
  }
  spinner.stop();
  return true;
}

template <size_t DOF>
bool Wam_Node<DOF>::joint_traj_cb(wam_srvs::JointTrajectoryMove::Request& req, wam_srvs::JointTrajectoryMove::Response& res) {
  wam_interface.stop();
  ros::AsyncSpinner spinner(2);
  spinner.start();
  for (int i = 0; i < req.joint_trajectory.points.size(); i++) {
    if (req.joint_trajectory.points[i].positions.size() != DOF) {
      ROS_ERROR("Invalid Joint Trajectory command recieved. Joint States != DOF");
      res.response = false;
      return false;
    }
    wam_interface.setStartStateToCurrentState();
    wam_interface.setMaxVelocityScalingFactor(max_velocity_scaling_factor);
    wam_interface.setJointValueTarget(req.joint_trajectory.points[i].positions);
    moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
    bool success = (wam_interface.plan(wam_plan) ==
                    moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
      ROS_INFO_STREAM("Moving WAM to Joint Position: \n"
                      << req.joint_trajectory.points[i]);
      wam_interface.execute(
          wam_plan);  // execute plan in a blocking manner. Completes on
                      // trajectory point before going to the next
    } else {
      ROS_INFO_STREAM("Could not move WAM to Joint Position: \n"
                      << req.joint_trajectory.points[i]);
      ROS_ERROR("Aborting Trajectory");
      res.response = false;
      spinner.stop();
      return false;
    }
  }
  res.response = true;
  spinner.stop();
  return true;
}

template <size_t DOF>
bool Wam_Node<DOF>::rand_move_cb(std_srvs::Empty::Request& req,
                            std_srvs::Empty::Response& res) {
  wam_interface.stop();
  ros::AsyncSpinner spinner(2);
  spinner.start();
  wam_interface.setStartStateToCurrentState();
  wam_interface.setMaxVelocityScalingFactor(max_velocity_scaling_factor);
  wam_interface.setRandomTarget();
  moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
  bool success = (wam_interface.plan(wam_plan) ==
                  moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success) {
    ROS_INFO("Moving WAM to Random Position");
    wam_interface.asyncExecute(wam_plan);
  } else {
    ROS_ERROR("Could not move WAM to Random Position");
  }
  spinner.stop();
  return true;
}

template <size_t DOF>
bool Wam_Node<DOF>::bhand_rand_move_cb(std_srvs::Empty::Request& req, std_srvs::Empty::Response& res) {
  bhand_interface.stop();
  ros::AsyncSpinner spinner(2);
  spinner.start();
  bhand_interface.setStartStateToCurrentState();
  bhand_interface.setMaxVelocityScalingFactor(max_velocity_scaling_factor);
  bhand_interface.setRandomTarget();
  moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
  bool success = (bhand_interface.plan(wam_plan) ==
                  moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success) {
    ROS_INFO("Moving Barrett Hand to Random Position");
    bhand_interface.asyncExecute(wam_plan);
  } else {
    ROS_ERROR("Could not move Barrett Hand to Random Position");
  }
  spinner.stop();
  return true;
}

template <size_t DOF>
bool Wam_Node<DOF>::idle_cb(wam_srvs::Idle::Request& req,
                       wam_srvs::Idle::Response& res) {
  if (req.idle) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    isTrajActive = false;
    wam_interface.stop(); //stop any trajectory execution, if one is active
    res.response = true;
    spinner.stop();
    return true;
  }
}

template <size_t DOF>
bool Wam_Node<DOF>::hold_cart_position_cb(wam_srvs::HoldCartPosition::Request& req,
                           wam_srvs::HoldCartPosition::Response& res) {
   wam_interface.stop();
   if (req.hold) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    geometry_msgs::PoseStamped currPose = wam_interface.getCurrentPose();
    wam_interface.setStartStateToCurrentState();
    wam_interface.setMaxVelocityScalingFactor(max_velocity_scaling_factor);
    wam_interface.setPositionTarget(currPose.pose.position.x, currPose.pose.position.y, currPose.pose.position.z);  
    moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
    bool success = (wam_interface.plan(wam_plan) ==
                    moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
      ROS_INFO("Holding Cartesian Position");
      wam_interface.asyncExecute(wam_plan);
      res.response = true;
    } else {
      ROS_ERROR("Could not Hold Cartesian Position");
      res.response = false;
    }
    spinner.stop();
    return true;
  } else {
    ROS_INFO("Releasing Cartesian Position hold");
    res.response = true;
  } 
}

template <size_t DOF>
bool Wam_Node<DOF>::hold_cart_pose_cb(wam_srvs::HoldCartPose::Request& req,
                                      wam_srvs::HoldCartPose::Response& res) {
  wam_interface.stop();
  if (req.hold) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    wam_interface.setStartStateToCurrentState();
    wam_interface.setMaxVelocityScalingFactor(max_velocity_scaling_factor);
    wam_interface.setPoseTarget(wam_interface.getCurrentPose());
    moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
    bool success = (wam_interface.plan(wam_plan) ==
                    moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
      ROS_INFO("Holding Cartesian Pose");
      wam_interface.asyncExecute(wam_plan);
      res.response = true;
    } else {
      ROS_ERROR("Could not hold Cartesian Pose");
      res.response = false;
    }
    spinner.stop();
    return true;
  } else {
    ROS_INFO("Releasing Cartesian Pose hold");
    res.response = true;
  }
}

template <size_t DOF>
bool Wam_Node<DOF>::hold_joint_position_cb(wam_srvs::HoldJointPosition::Request& req,
                            wam_srvs::HoldJointPosition::Response& res) {
   wam_interface.stop();
   if (req.hold) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    wam_interface.setStartStateToCurrentState();
    wam_interface.setMaxVelocityScalingFactor(max_velocity_scaling_factor);
    wam_interface.setJointValueTarget(wam_interface.getCurrentJointValues());
    moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
    bool success = (wam_interface.plan(wam_plan) ==
                    moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
      ROS_INFO("Holding Joint Position");
      wam_interface.asyncExecute(wam_plan);
      res.response = true;
    } else {
      ROS_ERROR("Could not hold Joint Position");
      res.response = false;
    }
    spinner.stop();
    return true;
  } else {
    ROS_INFO("Releasing Joint Position hold");
    res.response = true;
  }
}

template <size_t DOF>
bool Wam_Node<DOF>::hold_cart_orientation_cb(
    wam_srvs::HoldCartOrientation::Request& req,
    wam_srvs::HoldCartOrientation::Response& res) {
  wam_interface.stop();
  if (req.hold) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    wam_interface.setStartStateToCurrentState();
    wam_interface.setMaxVelocityScalingFactor(max_velocity_scaling_factor);
    std::vector<double> currRPY = wam_interface.getCurrentRPY();
    wam_interface.setRPYTarget(currRPY[0], currRPY[1], currRPY[2]);
    moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
    bool success = (wam_interface.plan(wam_plan) ==
                    moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
      ROS_INFO("Holding Cartesian Orientation");
      wam_interface.asyncExecute(wam_plan);
      res.response = true;
    } else {
      ROS_ERROR("Could not hold Cartesian Orientation");
      res.response = false;
    }
    spinner.stop();
    return true;
  } else {
    ROS_INFO("Releasing Cartesian Orientation hold");
    res.response = true;
  }
}

template <size_t DOF>                              
bool Wam_Node<DOF>::gravity_comp_cb(wam_srvs::GravityCompensate::Request& req,
                     wam_srvs::GravityCompensate::Response& res) {
  if (req.gravity_comp) {
    ROS_INFO("Gravity Compensation turned on");
    res.response = true;
  } else {
    ROS_INFO("Gravity Compensation turned off");
    res.response = true;
  }
}

template <size_t DOF>                     
bool Wam_Node<DOF>::move_home_cb(wam_srvs::MoveToHome::Request& req,
                  wam_srvs::MoveToHome::Response& res) {
  wam_interface.stop();
  if (req.move_home) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    wam_interface.setStartStateToCurrentState();
    wam_interface.setMaxVelocityScalingFactor(max_velocity_scaling_factor);
    wam_interface.setJointValueTarget(parseHomeData());
    moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
    bool success = (wam_interface.plan(wam_plan) ==
                    moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
      ROS_INFO("Moving WAM Home");
      wam_interface.asyncExecute(wam_plan);
      res.response = true;
    } else {
      ROS_ERROR("Could not move WAM Home");
      res.response = false;
    }
    spinner.stop();
    return true;
  }
}

template <size_t DOF>
bool Wam_Node<DOF>::velocity_limit_cb(wam_srvs::VelocityLimit::Request& req, wam_srvs::VelocityLimit::Response& res) {
  ros::AsyncSpinner spinner(1);
  spinner.start();
  ROS_INFO("Setting WAM Velocity Limit");
  max_velocity_scaling_factor = (req.velocity_limit)/10;
  wam_interface.setMaxVelocityScalingFactor(max_velocity_scaling_factor);
  spinner.stop();
}

template <size_t DOF>
geometry_msgs::Twist Wam_Node<DOF>::calcToolVelocity(
    geometry_msgs::Point curToolPosition,
    geometry_msgs::Point prevToolPosition, std::vector<double> curToolRPY,
    std::vector<double> prevToolRPY, ros::Time curVelPubTime, ros::Time prevVelPubTime) {
  geometry_msgs::Twist toolVelocity;
  toolVelocity.linear.x = (curToolPosition.x - prevToolPosition.x) /
                          (curVelPubTime.toSec() - prevVelPubTime.toSec());
  toolVelocity.linear.y = (curToolPosition.y - prevToolPosition.y) /
                          (curVelPubTime.toSec() - prevVelPubTime.toSec());
  toolVelocity.linear.z = (curToolPosition.z - prevToolPosition.z) /
                          (curVelPubTime.toSec() - prevVelPubTime.toSec());
  toolVelocity.angular.x = (curToolRPY.at(0) - prevToolRPY.at(0)) /
                           (curVelPubTime.toSec() - prevVelPubTime.toSec());
  toolVelocity.angular.y = (curToolRPY.at(1) - prevToolRPY.at(1)) /
                           (curVelPubTime.toSec() - prevVelPubTime.toSec());
  toolVelocity.angular.z = (curToolRPY.at(2) - prevToolRPY.at(2)) /
                           (curVelPubTime.toSec() - prevVelPubTime.toSec());
  return toolVelocity;
}

template <size_t DOF>
sensor_msgs::JointState Wam_Node<DOF>::calcJointVelocity(
    std::vector<double> curJointVelocity, std::vector<double> prevJointVelocity,
    ros::Time curVelPubTime, ros::Time prevVelPubTime) {
  sensor_msgs::JointState jointVelocity;
  jointVelocity.velocity.resize(DOF);
  int noZeros = 0; //check how many joint velocities are 0. If all are 0, then set trajStatus to false.
  for (int i = 0; i < (int)DOF; i++) {
    jointVelocity.velocity.at(i) =
        (curJointVelocity.at(i) - prevJointVelocity.at(i)) /
        (curVelPubTime.toSec() - prevVelPubTime.toSec());
    if (jointVelocity.velocity.at(i) > ((max_velocity_scaling_factor * 10) + 0.1)) {
      ROS_ERROR("Velocity Limit reached");
    } 
    if (jointVelocity.velocity.at(i) == 0) {
      noZeros = noZeros + 1;
    }
  }
  if (noZeros == DOF) {
    trajStatus = false;
  } else {
    trajStatus = true;
  }
  return jointVelocity;
}

template <size_t DOF>
void Wam_Node<DOF>::publishWAM() {
  ros::AsyncSpinner spinner(1);
  spinner.start();
  curPose = wam_interface.getCurrentPose();
  wam_tool_pose_pub.publish(curPose);
  if (firstPublish) {
    firstPublish = false;
    prevVelPubTime = ros::Time::now();
    prevJointVelocity = wam_interface.getCurrentJointValues();
    prevToolPosition = curPose.pose.position;
    prevToolRPY = wam_interface.getCurrentRPY();
    sensor_msgs::JointState wamVelocity;
    wamVelocity.velocity.resize(DOF);
    for (int i = 0; i < (int)DOF; i++) {
      wamVelocity.velocity.at(i) = 0;
    }
    toolVelocity.linear.x = 0;
    toolVelocity.linear.y = 0;
    toolVelocity.linear.z = 0;
    toolVelocity.angular.x = 0;
    toolVelocity.angular.y = 0;
    toolVelocity.angular.z = 0;
    wam_tool_velocity_pub.publish(toolVelocity);
  } else {
    curVelPubTime = ros::Time::now();
    curToolPosition = curPose.pose.position;
    curJointVelocity = wam_interface.getCurrentJointValues();
    curToolRPY = wam_interface.getCurrentRPY();
    wam_tool_velocity_pub.publish(
        calcToolVelocity(curToolPosition, prevToolPosition, curToolRPY,
                         prevToolRPY, curVelPubTime, prevVelPubTime));
    wam_joint_velocity_pub.publish(calcJointVelocity(
        curJointVelocity, prevJointVelocity, curVelPubTime, prevVelPubTime));
    prevVelPubTime = curVelPubTime;
    prevToolPosition = curToolPosition;
    prevJointVelocity = curJointVelocity;
    prevToolRPY = curToolRPY;
    std_msgs::Bool trajStatusMsg;
    trajStatusMsg.data = trajStatus;
    trajStatusPublisher.publish(trajStatusMsg);
  }
  spinner.stop();
}
template <size_t DOF>
void Wam_Node<DOF>::cur_joint_pos_cb(const sensor_msgs::JointState::ConstPtr& msg) {
    curJP = *msg;
}

template <size_t DOF>
void Wam_Node<DOF>::rt_joint_position_cb(const wam_msgs::RTJointPositions::ConstPtr& msg) {
  sensor_msgs::JointState wam_rt_jp;
  if (msg->joint_states.size() != DOF) {
    ROS_ERROR("Invalid number of Joint Positions received. Please enter %lu Joint Positions", DOF);
    return;
  } else {
    wam_rt_jp.position.resize(DOF);
    wam_rt_jp.velocity.resize(DOF);
    wam_rt_jp.effort.resize(DOF);
    wam_rt_jp.name.resize(DOF);
    wam_rt_jp.header.stamp = ros::Time::now();
    for (int i = 0; i < msg->joint_states.size(); i++){
      wam_rt_jp.name.at(i) = "q" + std::to_string(i+1);
      wam_rt_jp.position.at(i) = msg->joint_states.at(i);
      wam_rt_jp.velocity.at(i) = 0;
      wam_rt_jp.effort.at(i) = 0;
    }
    wam_joint_position_pub.publish(wam_rt_jp);
  } 
}

template <size_t DOF>
void Wam_Node<DOF>::rt_linear_angular_velocity_cb( 
    const wam_msgs::RTLinearandAngularVelocity::ConstPtr& msg) {
  if (firstRTmsg) {
    firstRTmsg = false;
    RTPubFrequency = 250;
    RTTrajTime = RT_TIMEOUT;
    std::vector<double> jointValues = curJP.position;
    wamState->setJointGroupPositions ("wam", jointValues);
    wamState->update();
    Eigen::MatrixXd wamJacobian(6,DOF);
    wamJacobian = wamState->getJacobian(wamState->getJointModelGroup("wam"));
    Eigen::VectorXd qdot(DOF);
    Eigen::VectorXd goalTwist(6);
    goalTwist(0) = msg->linear_velocity_direction[0] * msg->linear_velocity_magnitude;
    goalTwist(1) = msg->linear_velocity_direction[1] * msg->linear_velocity_magnitude;
    goalTwist(2) = msg->linear_velocity_direction[2] * msg->linear_velocity_magnitude;
    goalTwist(3) = msg->angular_velocity_direction[0] * msg->angular_velocity_magnitude;
    goalTwist(4) = msg->angular_velocity_direction[1] * msg->angular_velocity_magnitude;
    goalTwist(5) = msg->angular_velocity_direction[2] * msg->angular_velocity_magnitude;
    Eigen::MatrixXd pinv = wamJacobian.completeOrthogonalDecomposition().pseudoInverse();
    qdot = pinv * goalTwist;
    for (int i = 0; i < (int)DOF; i++) {
      RTGoalVelocity.push_back(qdot(i));
    }
    std::thread moveToThread(&Wam_Node::moveToThreadCB,this);
    moveToThread.detach();
  } else {
    updateRT = true;
    wamState->setJointGroupPositions ("wam", curJP.position);
    wamState->update();
    Eigen::MatrixXd wamJacobian(6,DOF);
    wamJacobian = wamState->getJacobian(wamState->getJointModelGroup("wam"));
    Eigen::VectorXd qdot(DOF);
    Eigen::VectorXd goalTwist(6);
    goalTwist(0) = msg->linear_velocity_direction[0] * msg->linear_velocity_magnitude;
    goalTwist(1) = msg->linear_velocity_direction[1] * msg->linear_velocity_magnitude;
    goalTwist(2) = msg->linear_velocity_direction[2] * msg->linear_velocity_magnitude;
    goalTwist(3) = msg->angular_velocity_direction[0] * msg->angular_velocity_magnitude;
    goalTwist(4) = msg->angular_velocity_direction[1] * msg->angular_velocity_magnitude;
    goalTwist(5) = msg->angular_velocity_direction[2] * msg->angular_velocity_magnitude;
    Eigen::MatrixXd pinv = wamJacobian.completeOrthogonalDecomposition().pseudoInverse();
    qdot = pinv * goalTwist;
    for (int i = 0; i < (int)DOF; i++) {
      RTGoalVelocity.at(i) = qdot(i);
    }
  }
}

template <size_t DOF>
void Wam_Node<DOF>::rt_angular_velocity_cb(const wam_msgs::RTAngularVelocity::ConstPtr& msg) {
  if (firstRTmsg) {
    firstRTmsg = false;
    RTPubFrequency = 250;
    RTTrajTime = RT_TIMEOUT;
    std::vector<double> jointValues = curJP.position;
    wamState->setJointGroupPositions ("wam", jointValues);
    wamState->update();
    Eigen::MatrixXd wamJacobian(6,DOF);
    wamJacobian = wamState->getJacobian(wamState->getJointModelGroup("wam"));
    Eigen::VectorXd qdot(DOF);
    Eigen::VectorXd goalTwist(6);
    goalTwist(0) = 0;
    goalTwist(1) = 0;
    goalTwist(2) = 0;
    goalTwist(3) = msg->direction[0] * msg->magnitude;
    goalTwist(4) = msg->direction[1] * msg->magnitude;
    goalTwist(5) = msg->direction[2] * msg->magnitude;
    Eigen::MatrixXd pinv = wamJacobian.completeOrthogonalDecomposition().pseudoInverse();
    qdot = pinv * goalTwist;
    for (int i = 0; i < (int)DOF; i++) {
      RTGoalVelocity.push_back(qdot(i));
    }
    std::thread moveToThread(&Wam_Node::moveToThreadCB,this);
    moveToThread.detach();
  } else {
    updateRT = true;
    wamState->setJointGroupPositions ("wam", curJP.position);
    wamState->update();
    Eigen::MatrixXd wamJacobian(6,DOF);
    wamJacobian = wamState->getJacobian(wamState->getJointModelGroup("wam"));
    Eigen::VectorXd qdot(DOF);
    Eigen::VectorXd goalTwist(6);
    goalTwist(0) = 0;
    goalTwist(1) = 0;
    goalTwist(2) = 0;
    goalTwist(3) = msg->direction[0] * msg->magnitude;
    goalTwist(4) = msg->direction[1] * msg->magnitude;
    goalTwist(5) = msg->direction[2] * msg->magnitude;
    Eigen::MatrixXd pinv = wamJacobian.completeOrthogonalDecomposition().pseudoInverse();
    qdot = pinv * goalTwist;
    for (int i = 0; i < (int)DOF; i++) {
      RTGoalVelocity.at(i) = qdot(i);
    }
  }
}

template <size_t DOF>
void Wam_Node<DOF>::rt_linear_velocity_cb(const wam_msgs::RTLinearVelocity::ConstPtr& msg) {
  if (firstRTmsg) {
    firstRTmsg = false;
    RTPubFrequency = 250;
    RTTrajTime = RT_TIMEOUT;
    std::vector<double> jointValues = curJP.position;
    wamState->setJointGroupPositions ("wam", jointValues);
    wamState->update();
    Eigen::MatrixXd wamJacobian(6,DOF);
    wamJacobian = wamState->getJacobian(wamState->getJointModelGroup("wam"));
    Eigen::VectorXd qdot(DOF);
    Eigen::VectorXd goalTwist(6);
    goalTwist(0) = msg->direction[0] * msg->magnitude;
    goalTwist(1) = msg->direction[1] * msg->magnitude;
    goalTwist(2) = msg->direction[2] * msg->magnitude;
    goalTwist(3) = 0;
    goalTwist(4) = 0;
    goalTwist(5) = 0;
    Eigen::MatrixXd pinv = wamJacobian.completeOrthogonalDecomposition().pseudoInverse();
    qdot = pinv * goalTwist;
    for (int i = 0; i < (int)DOF; i++) {
      RTGoalVelocity.push_back(qdot(i));
    }
    std::thread moveToThread(&Wam_Node::moveToThreadCB,this);
    moveToThread.detach();
  } else {
    updateRT = true;
    wamState->setJointGroupPositions ("wam", curJP.position);
    wamState->update();
    Eigen::MatrixXd wamJacobian(6,DOF);
    wamJacobian = wamState->getJacobian(wamState->getJointModelGroup("wam"));
    Eigen::VectorXd qdot(DOF);
    Eigen::VectorXd goalTwist(6);
    goalTwist(0) = msg->direction[0] * msg->magnitude;
    goalTwist(1) = msg->direction[1] * msg->magnitude;
    goalTwist(2) = msg->direction[2] * msg->magnitude;
    goalTwist(3) = 0;
    goalTwist(4) = 0;
    goalTwist(5) = 0;
    Eigen::MatrixXd pinv = wamJacobian.completeOrthogonalDecomposition().pseudoInverse();
    qdot = pinv * goalTwist;
    for (int i = 0; i < (int)DOF; i++) {
      RTGoalVelocity.at(i) = qdot(i);
    }
  }
}

template <size_t DOF>
void Wam_Node<DOF>::rt_cart_position_cb(const wam_msgs::RTCartPosition::ConstPtr& msg) {
  wamState->setJointGroupPositions("wam", curJP.position);
  wamState->update();
  geometry_msgs::Pose goalPose;
  goalPose.position = msg->point;
  goalPose.orientation = curPose.pose.orientation;
  wamState->setFromIK(
      wamState->getJointModelGroup("wam"),
      goalPose);
  sensor_msgs::JointState goalJS;
  goalJS.position.resize(DOF);
  goalJS.velocity.resize(DOF);
  goalJS.effort.resize(DOF);
  goalJS.name.resize(DOF);
  wamState->copyJointGroupPositions("wam", goalJS.position);
  for (int i = 0; i < (int)DOF; i++) {
    goalJS.name.at(i) = "q" + std::to_string(i + 1);
    goalJS.velocity.at(i) = 0;
    goalJS.effort.at(i) = 0;
  }
  wam_joint_position_pub.publish(goalJS);
}

template <size_t DOF>
void Wam_Node<DOF>::rt_cart_orientation_cb(const wam_msgs::RTCartOrientation::ConstPtr& msg) {
  wamState->setJointGroupPositions("wam", curJP.position);
  wamState->update();
  geometry_msgs::Pose goalPose;
  goalPose.position = curPose.pose.position;
  goalPose.orientation = msg->orientation;
  wamState->setFromIK(
      wamState->getJointModelGroup("wam"),
      goalPose);
  sensor_msgs::JointState goalJS;
  goalJS.position.resize(DOF);
  goalJS.velocity.resize(DOF);
  goalJS.effort.resize(DOF);
  goalJS.name.resize(DOF);
  wamState->copyJointGroupPositions("wam", goalJS.position);
  for (int i = 0; i < (int)DOF; i++) {
    goalJS.name.at(i) = "q" + std::to_string(i + 1);
    goalJS.velocity.at(i) = 0;
    goalJS.effort.at(i) = 0;
  }
  wam_joint_position_pub.publish(goalJS);
}

template <size_t DOF>
void Wam_Node<DOF>::rt_cart_pose_cb(const wam_msgs::RTCartPose::ConstPtr& msg) {
  wamState->setJointGroupPositions("wam", curJP.position);
  wamState->update();
  geometry_msgs::Pose goalPose;
  goalPose.position = msg->point;
  goalPose.orientation = msg->orientation;
  wamState->setFromIK(
      wamState->getJointModelGroup("wam"),
      goalPose);
  sensor_msgs::JointState goalJS;
  goalJS.position.resize(DOF);
  goalJS.velocity.resize(DOF);
  goalJS.effort.resize(DOF);
  goalJS.name.resize(DOF);
  wamState->copyJointGroupPositions("wam", goalJS.position);
  for (int i = 0; i < (int)DOF; i++) {
    goalJS.name.at(i) = "q" + std::to_string(i + 1);
    goalJS.velocity.at(i) = 0;
    goalJS.effort.at(i) = 0;
  }
  wam_joint_position_pub.publish(goalJS);
}

template <size_t DOF>
void Wam_Node<DOF>::moveToThreadCB() {
  updateRT = true;
  while (updateRT) {
    updateRT = false; //only executes while loop once, unless user sets updateRT to update goal values
    isTrajActive = true;
    sensor_msgs::JointState goalJP;
    sensor_msgs::JointState jpMsg;
    goalJP.position.resize(DOF);
    jpMsg.position.resize(DOF);
    jpMsg.velocity.resize(DOF);
    jpMsg.effort.resize(DOF);
    jpMsg.name.resize(DOF);
    std::vector<double> stepSize;
    int noPoints = RTPubFrequency * RTTrajTime;
    ros::Rate r(RTPubFrequency);
    double timeStep = RTTrajTime/noPoints;
    for (int i = 0; i < (int)DOF; i++) {
      goalJP.position.at(i) = curJP.position.at(i) + (RTGoalVelocity.at(i) * RTTrajTime);
      stepSize.push_back((goalJP.position.at(i) - curJP.position.at(i)) / noPoints);
    }
    jpMsg = curJP;
    while (isTrajActive && noPoints != 0) {
      if (updateRT){
        break;
      }
      for (int i = 0; i < (int)DOF; i++) {
        jpMsg.name.at(i) = "q" + std::to_string(i + 1);
        jpMsg.velocity.at(i) = 0;
        jpMsg.effort.at(i) = 0;
        jpMsg.position.at(i) = jpMsg.position.at(i) + stepSize.at(i);
      }
      wam_joint_position_pub.publish(jpMsg);
      r.sleep();
      noPoints = noPoints - 1;
    }
  }
  firstRTmsg = true;
}

template <size_t DOF>
void Wam_Node<DOF>::rt_joint_velocity_cb(const wam_msgs::RTJointVelocities::ConstPtr& msg) {
  if (msg->velocities.size() != (int)DOF) {
    ROS_ERROR("Invalid Joint Velocity command. Please enter %lu Joint Velocities.",DOF);
    return;
  }
  if (firstRTmsg) {
    firstRTmsg = false;
    RTPubFrequency = 250;
    RTTrajTime = RT_TIMEOUT;
    RTGoalVelocity = msg->velocities;
    std::thread moveToThread(&Wam_Node::moveToThreadCB,this);
    moveToThread.detach();
  } else {
    updateRT = true;
    RTGoalVelocity = msg->velocities;
  }
}

template <size_t DOF>
int wam_main(bool foundHand, bool foundFTS) {
  ros::NodeHandle n;
  auto wam_joint_position_pub =
      n.advertise<sensor_msgs::JointState>("/joint_states", 100);
  moveit::planning_interface::MoveGroupInterface wam_interface("wam");
  moveit::planning_interface::MoveGroupInterface bhand_interface("barrett_hand");
 ros::AsyncSpinner spinner(2);
 spinner.start();
 robot_state::RobotStatePtr kinematic_state = wam_interface.getCurrentState();
 spinner.stop();
  Wam_Node<DOF> wam_node(wam_interface, bhand_interface, wam_joint_position_pub);
  wam_node.wamState = kinematic_state;
  ros::Rate loop_rate(250);
  wam_interface.setStartStateToCurrentState();
  wam_node.wam_tool_pose_pub =
      n.advertise<geometry_msgs::PoseStamped>("/wam/ToolPose", 100);
  wam_node.wam_tool_velocity_pub = n.advertise<geometry_msgs::Twist>("/wam/toolVelocity", 100);
  wam_node.wam_joint_velocity_pub =
      n.advertise<sensor_msgs::JointState>("/wam/jointVelocity", 100);
  wam_node.trajStatusPublisher = n.advertise<std_msgs::Bool>("/wam/trajectoryStatus", 100);
  ros::ServiceServer joint_move_srv = n.advertiseService("/wam/moveToJointPosition", &Wam_Node<DOF>::joint_move_cb, &wam_node);
  ros::ServiceServer cart_ortn_move_srv = n.advertiseService("/wam/moveToCartOrientation", &Wam_Node<DOF>::cart_ortn_move_cb, &wam_node);
  ros::ServiceServer cart_position_move_srv = n.advertiseService("/wam/moveToCartPosition", &Wam_Node<DOF>::cart_pos_move_cb, &wam_node);
  ros::ServiceServer pose_move_srv = n.advertiseService("/wam/moveToCartPose", &Wam_Node<DOF>::pose_move_cb, &wam_node);
  ros::ServiceServer joint_traj_srv = n.advertiseService("/wam/moveToJointTrajectory", &Wam_Node<DOF>::joint_traj_cb, &wam_node);
  ros::ServiceServer home_srv = n.advertiseService("/wam/moveHome", &Wam_Node<DOF>::move_home_cb, &wam_node); 
  ros::ServiceServer idle_srv = n.advertiseService("/wam/idle", &Wam_Node<DOF>::idle_cb, &wam_node);  
  ros::ServiceServer hold_cart_position_srv = n.advertiseService("/wam/holdCartPosition", &Wam_Node<DOF>::hold_cart_position_cb, &wam_node);  
  ros::ServiceServer hold_joint_pos_srv = n.advertiseService("/wam/holdJointPosition", &Wam_Node<DOF>::hold_joint_position_cb, &wam_node);  
  ros::ServiceServer hold_cart_orientation_srv = n.advertiseService("/wam/holdCartOrientation", &Wam_Node<DOF>::hold_cart_orientation_cb, &wam_node);  
  ros::ServiceServer hold_cart_pose = n.advertiseService("/wam/holdCartPose", &Wam_Node<DOF>::hold_cart_pose_cb, &wam_node);  
  ros::ServiceServer gravity_comp_srv = n.advertiseService("/wam/gravityCompensate", &Wam_Node<DOF>::gravity_comp_cb, &wam_node);
  ros::ServiceServer velocity_limit_srv = n.advertiseService("/wam/setVelocityLimit", &Wam_Node<DOF>::velocity_limit_cb, &wam_node); 
  //for testing purposes 
  ros::ServiceServer rand_pos_move_srv = n.advertiseService("/wam/moveToRandomPosition", &Wam_Node<DOF>::rand_move_cb, &wam_node);
  ros::ServiceServer bhand_rand_move_srv = n.advertiseService("/bhand/moveToRandomPosition", &Wam_Node<DOF>::bhand_rand_move_cb, &wam_node); 
  //Subscribers
  ros::Subscriber cur_joint_pos_sub = n.subscribe("/joint_states", 100, &Wam_Node<DOF>::cur_joint_pos_cb, &wam_node);
  ros::Subscriber rt_joint_position_sub = n.subscribe("/wam/RTJointPositionCMD", 100, &Wam_Node<DOF>::rt_joint_position_cb, &wam_node);
  ros::Subscriber rt_pose_velocty_sub = n.subscribe("/wam/RTLinearandAngularVelocityCMD", 100, &Wam_Node<DOF>::rt_linear_angular_velocity_cb, &wam_node);
  ros::Subscriber rt_angular_velocity_sub = n.subscribe("/wam/RTAngularVelocityCMD", 100, &Wam_Node<DOF>::rt_angular_velocity_cb, &wam_node);
  ros::Subscriber rt_linear_velocity_sub = n.subscribe("/wam/RTLinearVelocityCMD", 100, &Wam_Node<DOF>::rt_linear_velocity_cb, &wam_node);
  ros::Subscriber rt_cart_position_sub = n.subscribe("/wam/RTCartPositionCMD", 100, &Wam_Node<DOF>::rt_cart_position_cb, &wam_node);
  ros::Subscriber rt_cart_pose_sub = n.subscribe("/wam/RTCartPoseCMD", 100, &Wam_Node<DOF>::rt_cart_pose_cb, &wam_node);
  ros::Subscriber rt_cart_orientation_sub = n.subscribe("/wam/RTCartOrientationCMD", 100, &Wam_Node<DOF>::rt_cart_orientation_cb, &wam_node);
  ros::Subscriber rt_joint_velocity_sub = n.subscribe("/wam/RTJointVelocityCMD", 100, &Wam_Node<DOF>::rt_joint_velocity_cb, &wam_node);
  while (ros::ok()) {
    wam_node.publishWAM();
    ros::spinOnce();
    loop_rate.sleep();
  }
  return 0;
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "wam_node_sim");
  if (argc == 2) {  //no hand or FTS
    if (atoi(argv[1]) == 4) {
      ROS_INFO("Starting node with 4DOF Link");
      return wam_main<4>(false, false);
    } else if (atoi(argv[1]) == 7) {
      ROS_INFO("Starting node with 7DOF Link");
      return wam_main<7>(false, false);
    } else {
      ROS_WARN("Invalid DOF arg specified. Defaulting to 4DOF");
      return wam_main<4>(false, false);
    }
  } else if (argc == 3) {  // barrett hand only
    if (atoi(argv[1]) == 4) {
      ROS_INFO("Starting node with 4DOF Link and Barrett Hand");
      return wam_main<4>(true, false);
    } else if (atoi(argv[1]) == 7) {
      ROS_INFO("Starting node with 7DOF Link and Barrett Hand");
      return wam_main<7>(true, false);
    } else {
      ROS_WARN("Invalid DOF arg specified. Defaulting to 4DOF");
      return wam_main<4>(false, false);
    }
  } else if (argc == 4) { //barrett hand and FTS
    if (atoi(argv[1]) == 4) {
      ROS_INFO("Starting node with 4DOF Link, Barrett Hand and FTS");
      return wam_main<4>(true, true);
    } else if (atoi(argv[1]) == 7) {
      ROS_INFO("Starting node with 7DOF Link, Barrett Hand and FTS");
      return wam_main<7>(true, true);
    } else {
      ROS_WARN("Invalid DOF arg specified. Defaulting to 4DOF");
      return wam_main<4>(false, false);
    }
  } else {
    ROS_WARN("DOF argument not specified. Defaulting to 4DOF");
    return wam_main<4>(false, false);
  }
}