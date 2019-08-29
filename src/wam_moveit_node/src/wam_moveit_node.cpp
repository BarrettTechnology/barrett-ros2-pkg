#include <iostream>
#include <ros/ros.h>
#include <memory>
#include <fstream>
#include <algorithm>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include "sensor_msgs/JointState.h"
#include "geometry_msgs/PoseStamped.h"
#include "geometry_msgs/Quaternion.h"
#include "geometry_msgs/Point.h"
#include "trajectory_msgs/JointTrajectory.h"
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
#include "std_srvs/Empty.h" //for Random Pose Move service

double goal_tolerance = 0.01; //defines goal tolerance for moveit control
double max_velocity_scaling_factor = 1;  //Set a scaling factor for optionally reducing the maximum joint velocity in moveit
const char zeroCalConfig4[] = "/etc/barrett/calibration_data/wam4/zerocal.conf";
const char zeroCalConfig7w[] = "/etc/barrett/calibration_data/wam7w/zerocal.conf";

template <size_t DOF>
class Wam_Node {
 private:
  moveit::planning_interface::MoveGroupInterface& wam_interface;
  std::vector<double> parseHomeData();
  geometry_msgs::Pose msg;
  sensor_msgs::JointState jp;
 public:
  ros::Publisher wam_tool_pose_pub;
  void jp_sub_cb(const sensor_msgs::JointState::ConstPtr& jp);
  //service callbacks
  bool joint_move_cb(wam_srvs::JointMove::Request& req, wam_srvs::JointMove::Response& res);
  bool cart_ortn_move_cb(wam_srvs::CartOrientationMove::Request& req, wam_srvs::CartOrientationMove::Response& res);
  bool cart_pos_move_cb(wam_srvs::CartPositionMove::Request& req, wam_srvs::CartPositionMove::Response& res);
  bool pose_move_cb(wam_srvs::CartPoseMove::Request& req, wam_srvs::CartPoseMove::Response& res);
  bool rand_move_cb(std_srvs::Empty::Request& req, std_srvs::Empty::Response& res);
  bool idle_cb(wam_srvs::Idle::Request& req, wam_srvs::Idle::Response& res);
  bool joint_tracj_cb(wam_srvs::JointTrajectoryMove::Request& req, wam_srvs::JointTrajectoryMove::Response& res);
  bool hold_cart_position_cb(wam_srvs::HoldCartPosition::Request& req, wam_srvs::HoldCartPosition::Response& res);
  bool hold_cart_pose_cb(wam_srvs::HoldCartPose::Request& req, wam_srvs::HoldCartPose::Response& res);
  bool hold_joint_position_cb(wam_srvs::HoldJointPosition::Request& req, wam_srvs::HoldJointPosition::Response& res);
  bool hold_cart_orientation_cb(wam_srvs::HoldCartOrientation::Request& req, wam_srvs::HoldCartOrientation::Response& res);
  bool gravity_comp_cb(wam_srvs::GravityCompensate::Request& req, wam_srvs::GravityCompensate::Response& res);
  bool move_home_cb(wam_srvs::MoveToHome::Request& req, wam_srvs::MoveToHome::Response& res);

  void publishWAM();
  Wam_Node(moveit::planning_interface::MoveGroupInterface& wam_interface_)
      : wam_interface(wam_interface_) {
    wam_interface.setMaxVelocityScalingFactor(max_velocity_scaling_factor);
    wam_interface.setGoalTolerance(goal_tolerance);
    ros::AsyncSpinner spinner(2);
    spinner.start();
    wam_interface.setStartStateToCurrentState();
    wam_interface.setJointValueTarget(parseHomeData());
    moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
    bool success = (wam_interface.plan(wam_plan) ==
                    moveit::planning_interface::MoveItErrorCode::SUCCESS);
    wam_interface.asyncExecute(wam_plan);
    spinner.stop();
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
bool Wam_Node<DOF>::joint_move_cb(wam_srvs::JointMove::Request& req,
                   wam_srvs::JointMove::Response& res) {
  ros::AsyncSpinner spinner(2);
  spinner.start();
  wam_interface.setStartStateToCurrentState();
  wam_interface.setJointValueTarget(req.joint_state);
  moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
  bool success = (wam_interface.plan(wam_plan) ==
                  moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success) {
    ROS_INFO_STREAM("Moving WAM to Joint Positions:\n" << req.joint_state);
    wam_interface.asyncExecute(wam_plan);  //execute plan in a non blocking manner. Allows for stopping trajectory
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
  ros::AsyncSpinner spinner(2);
  spinner.start();
  wam_interface.setStartStateToCurrentState();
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
  ros::AsyncSpinner spinner(2);
  spinner.start();
  wam_interface.setStartStateToCurrentState();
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
  ros::AsyncSpinner spinner(2);
  spinner.start();
  wam_interface.setStartStateToCurrentState();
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
bool Wam_Node<DOF>::joint_tracj_cb(wam_srvs::JointTrajectoryMove::Request& req, wam_srvs::JointTrajectoryMove::Response& res) {
  ros::AsyncSpinner spinner(2);
  spinner.start();
  for (int i = 0; i < req.joint_tracjectory.points.size(); i++) {
  wam_interface.setStartStateToCurrentState();
  wam_interface.setJointValueTarget(req.joint_tracjectory.points[i].positions);
  moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
  bool success = (wam_interface.plan(wam_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success) {
    ROS_INFO_STREAM("Moving WAM to Joint Position: \n" << req.joint_tracjectory.points[i]);
    wam_interface.asyncExecute(wam_plan);  //execute plan in a non blocking manner. Allows for stopping trajectory
    res.response = true;
  } else {
    ROS_INFO_STREAM("Could not move WAM to Joint Position: \n" << req.joint_tracjectory.points[i]);
    ROS_ERROR("Aborting Trajectory");
    res.response = false;
    spinner.stop();
    return false;
  }
  }
  spinner.stop();
  return true;
}

template <size_t DOF>
bool Wam_Node<DOF>::rand_move_cb(std_srvs::Empty::Request& req,
                            std_srvs::Empty::Response& res) {
  ros::AsyncSpinner spinner(2);
  spinner.start();
  wam_interface.setStartStateToCurrentState();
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
bool Wam_Node<DOF>::idle_cb(wam_srvs::Idle::Request& req,
                       wam_srvs::Idle::Response& res) {
  if (req.idle) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    wam_interface.setStartStateToCurrentState();
    //wam_interface.setJointValueTarget(
    //    wam_interface.getCurrentJointValues());  // set target to current value, overrides any previous goals
    wam_interface.clearPoseTargets();
    moveit::planning_interface::MoveGroupInterface::Plan wam_plan;
    bool success = (wam_interface.plan(wam_plan) ==
                    moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
      ROS_INFO("Idling WAM");
      wam_interface.asyncExecute(wam_plan);
      res.response = true;
    } else {
      ROS_ERROR("Could not Idle WAM");
      res.response = false;
    }
    spinner.stop();
    return true;
  }
}

template <size_t DOF>
bool Wam_Node<DOF>::hold_cart_position_cb(wam_srvs::HoldCartPosition::Request& req,
                           wam_srvs::HoldCartPosition::Response& res) {
   if (req.hold) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    geometry_msgs::PoseStamped currPose = wam_interface.getCurrentPose();
    wam_interface.setStartStateToCurrentState();
    wam_interface.setMaxVelocityScalingFactor(1.0);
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
  if (req.hold) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    wam_interface.setStartStateToCurrentState();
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
   if (req.hold) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    wam_interface.setStartStateToCurrentState();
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
  if (req.hold) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    wam_interface.setStartStateToCurrentState();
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
  if (req.move_home) {
    ros::AsyncSpinner spinner(2);
    spinner.start();
     wam_interface.setStartStateToCurrentState();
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
void Wam_Node<DOF>::publishWAM() {
  ros::AsyncSpinner spinner(1);
  spinner.start();
  wam_tool_pose_pub.publish(wam_interface.getCurrentPose());
  spinner.stop();
}

template <size_t DOF>
int wam_main() {
  ros::NodeHandle n;
   moveit::planning_interface::MoveGroupInterface wam_interface("wam");
  Wam_Node<DOF> wam_node(wam_interface);
  ros::Rate loop_rate(100);
  wam_interface.setStartStateToCurrentState();
  wam_node.wam_tool_pose_pub =
      n.advertise<geometry_msgs::PoseStamped>("/wam/ToolPose", 100);
  ros::ServiceServer joint_move_srv = n.advertiseService("/wam/moveToJointPosition", &Wam_Node<DOF>::joint_move_cb, &wam_node);
  ros::ServiceServer cart_ortn_move_srv = n.advertiseService("/wam/moveToCartOrientation", &Wam_Node<DOF>::cart_ortn_move_cb, &wam_node);
  ros::ServiceServer cart_position_move_srv = n.advertiseService("/wam/moveToCartPosition", &Wam_Node<DOF>::cart_pos_move_cb, &wam_node);
  ros::ServiceServer pose_move_srv = n.advertiseService("/wam/moveToCartPose", &Wam_Node<DOF>::pose_move_cb, &wam_node);
  ros::ServiceServer joint_traj_srv = n.advertiseService("/wam/moveToJointTrajectory", &Wam_Node<DOF>::joint_tracj_cb, &wam_node);
  ros::ServiceServer home_srv = n.advertiseService("/wam/moveHome", &Wam_Node<DOF>::move_home_cb, &wam_node); 
  ros::ServiceServer idle_srv = n.advertiseService("/wam/Idle", &Wam_Node<DOF>::idle_cb, &wam_node);  
  ros::ServiceServer hold_cart_position_srv = n.advertiseService("/wam/holdCartPosition", &Wam_Node<DOF>::hold_cart_position_cb, &wam_node);  
  ros::ServiceServer hold_joint_pos_srv = n.advertiseService("/wam/holdJointPosition", &Wam_Node<DOF>::hold_joint_position_cb, &wam_node);  
  ros::ServiceServer hold_cart_orientation_srv = n.advertiseService("/wam/holdCartOrientation", &Wam_Node<DOF>::hold_cart_orientation_cb, &wam_node);  
  ros::ServiceServer hold_cart_pose = n.advertiseService("/wam/holdCartPose", &Wam_Node<DOF>::hold_cart_pose_cb, &wam_node);  
  ros::ServiceServer gravity_comp_srv = n.advertiseService("/wam/gravityCompensate", &Wam_Node<DOF>::gravity_comp_cb, &wam_node);  
  //for testing purposes 
  ros::ServiceServer rand_pos_move_srv = n.advertiseService("/wam/moveToRandomPosition", &Wam_Node<DOF>::rand_move_cb, &wam_node); 
  while (ros::ok()) {
    wam_node.publishWAM();  //publish Tool Pose
    ros::spinOnce();
    loop_rate.sleep();
  }
  return 0;
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "wam_node_sim");
  if (argc == 2) {
    if (atoi(argv[1]) == 4) {
      ROS_INFO("Starting node with 7DOF Link");
      return wam_main<4>();
    } else if (atoi(argv[1]) == 7) {
      ROS_INFO("Starting node with 7DOF Link");
      return wam_main<7>();
    } else {
      ROS_WARN("Invalid DOF arg specified. Defaulting to 4DOF");
      return wam_main<4>();
    }
  } else {
    ROS_WARN("DOF argument not specified. Defaulting to 4DOF");
    return wam_main<4>();
  }
}