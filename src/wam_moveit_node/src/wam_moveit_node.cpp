#include <iostream>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include "sensor_msgs/JointState.h"
#include "geometry_msgs/Pose.h"
#include "geometry_msgs/Quaternion.h"
#include "geometry_msgs/Point.h"
#include "trajectory_msgs/JointTrajectory.h"
#include <eigen_conversions/eigen_msg.h>

class Wam_Node {
 public:
  ros::Publisher wam_tool_pose_pub;
  ros::NodeHandle n;
  geometry_msgs::Pose msg;
  robot_model_loader::RobotModelLoader robot_model_loader;
  robot_model::RobotModelPtr kinematic_model;
  robot_state::RobotStatePtr kinematic_state;
  void jp_sub_cb(const sensor_msgs::JointState::ConstPtr &jp);
};
void Wam_Node::jp_sub_cb(const sensor_msgs::JointState::ConstPtr &jp) {
  for (int i = 0; i < jp->position.size(); i++) {
  kinematic_state->setJointPositions("J"+std::to_string(i+1), &jp->position.at(i));  
  } 
  const Eigen::Affine3d &end_effector_state = kinematic_state->getGlobalLinkTransform("J"+std::to_string(jp->position.size()));
  tf::poseEigenToMsg(end_effector_state, msg);
  wam_tool_pose_pub.publish(msg);
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "wam_pose");
  ros::NodeHandle n;
  robot_model_loader::RobotModelLoader robot_model_loader("robot_description");
  robot_model::RobotModelPtr kinematic_model = robot_model_loader.getModel();
  robot_state::RobotStatePtr kinematic_state(
      new robot_state::RobotState(kinematic_model));
  Wam_Node wam_node;
  wam_node.robot_model_loader = robot_model_loader;
  wam_node.kinematic_model = kinematic_model;
  wam_node.kinematic_state = kinematic_state;
  wam_node.n = n;
  ros::Rate loop_rate(100);
  wam_node.wam_tool_pose_pub = n.advertise<geometry_msgs::Pose>("wam/ToolPose", 1000);
  ros::Subscriber wam_joint_states =
      n.subscribe("/joint_states", 1000, &Wam_Node::jp_sub_cb, &wam_node);
  while (ros::ok()) {
    ros::spinOnce();
    loop_rate.sleep();
  }
  return 0;
}