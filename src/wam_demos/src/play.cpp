#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <iostream>
#include <thread>
#include <stdlib.h>
#include "std_msgs/Bool.h"
#include "sensor_msgs/JointState.h"
#include "std_msgs/Header.h"
#include "wam_interface/RTJointPositions.h"
#include "wam_interface/RTLinearandAngularVelocity.h"
#include "wam_interface/RTCartPose.h"
#include "wam_interface/RTJointVelocities.h"
#include "wam_interface/Idle.h"
#include "wam_interface/JointMove.h"
bool trajStatus;
double threshold = 0.001;

bool checkMsg(wam_interface::RTJointPositions msg, std::vector<double> msg1) {
  int count = 0;
  for (int i = 0; i < msg.joint_states.size(); i++) {
    if (abs(msg.joint_states.at(i) - msg1.at(i)) < threshold) {
      count = count + 1;
    }
  }
  if (count == msg.joint_states.size()) {
    return true;
  }
  return false;
}


void playJointPositions(std::string bag_name, ros::Publisher rt_joint_position_publisher,
          ros::ServiceClient joint_position_move_client) {
  rosbag::Bag wam_bag;
  wam_bag.open(bag_name);
  ros::Time current_time = ros::Time::now();
  ros::Time prevTime = current_time;
  ros::Time current_msg_time;
  ros::Time prev_msg_time;
  bool first_check = true;
  bool second_check = true;
  std::vector<double> prev_msg;
  for (rosbag::MessageInstance const message_instance : rosbag::View(wam_bag)) {
    ros::Time current_time = ros::Time::now();
    current_msg_time = message_instance.getTime();
    if (first_check) {
      wam_interface::JointMove wam_jp_srv;
      sensor_msgs::JointState::ConstPtr start_joint_position = message_instance.instantiate<sensor_msgs::JointState>();
      wam_jp_srv.request.joint_state.position = start_joint_position->position;
      ROS_INFO_STREAM("Moving WAM to start pose " << *start_joint_position);
      if (!joint_position_move_client.call(wam_jp_srv)) { //move to start position at first check
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      } else if (!wam_jp_srv.response.response) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      }
      first_check = false;
      prev_msg_time = current_msg_time;
    }
    wam_interface::RTJointPositions::ConstPtr rt_bag_msg =
        message_instance.instantiate<wam_interface::RTJointPositions>();
    if (second_check) {
      if (rt_bag_msg != nullptr) {
        prev_msg = rt_bag_msg->joint_states;
        second_check = false;
      }
    }
    if (rt_bag_msg != nullptr) {
      while ((current_time - prevTime).toSec() <
             (current_msg_time - prev_msg_time).toSec()) {  // wait until (current_msg_time - prev_msg_time) has passed
        current_time = ros::Time::now();
      }
      prev_msg_time = current_msg_time;
      prevTime = current_time;
      rt_joint_position_publisher.publish(rt_bag_msg);
      prev_msg = rt_bag_msg->joint_states;
    }
  }
  wam_bag.close();
}

void playJointVelocities(std::string bag_name, ros::Publisher rt_jv_pub,
          ros::ServiceClient joint_position_move_client) {
  rosbag::Bag wam_bag;
  wam_bag.open(bag_name);
  ros::Time current_time = ros::Time::now();
  ros::Time prevTime = current_time;
  ros::Time current_msg_time;
  ros::Time prev_msg_time;
  bool first_check = true;
  for (rosbag::MessageInstance const message_instance : rosbag::View(wam_bag)) {
    ros::Time current_time = ros::Time::now();
    current_msg_time = message_instance.getTime();
    if (first_check) { //move to start position at first check
      wam_interface::JointMove wam_jp_srv;
      sensor_msgs::JointState::ConstPtr start_joint_position = message_instance.instantiate<sensor_msgs::JointState>();
      wam_jp_srv.request.joint_state.position = start_joint_position->position;
      if (!joint_position_move_client.call(wam_jp_srv)) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      } else if (!wam_jp_srv.response.response) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      }
      first_check = false;
      prev_msg_time = current_msg_time;
    }
    wam_interface::RTJointVelocities::ConstPtr rt_bag_msg =
        message_instance.instantiate<wam_interface::RTJointVelocities>();
    if (rt_bag_msg != nullptr) {
      while ((current_time - prevTime).toSec() <
             (current_msg_time - prev_msg_time).toSec()) {  //wait until (current_msg_time - prev_msg_time) has passed.
        current_time = ros::Time::now();
      }
      prev_msg_time = current_msg_time;
      prevTime = current_time;
      rt_jv_pub.publish(rt_bag_msg);
    }
  }
  wam_bag.close();
}

void playToolPoses(std::string bag_name, ros::Publisher rt_tp_pub,
          ros::ServiceClient joint_position_move_client) {
  rosbag::Bag wam_bag;
  wam_bag.open(bag_name);
  ros::Time current_time = ros::Time::now();
  ros::Time prevTime = current_time;
  ros::Time current_msg_time;
  ros::Time prev_msg_time;
  bool first_check = true;
  for (rosbag::MessageInstance const message_instance : rosbag::View(wam_bag)) {
    wam_interface::RTCartPose::ConstPtr rt_bag_msg =
        message_instance.instantiate<wam_interface::RTCartPose>();
    ros::Time current_time = ros::Time::now();
    current_msg_time = message_instance.getTime();
    if (first_check) { //move to start position at first check
      wam_interface::JointMove wam_jp_srv;
      sensor_msgs::JointState::ConstPtr start_joint_position = message_instance.instantiate<sensor_msgs::JointState>();
      wam_jp_srv.request.joint_state.position = start_joint_position->position;
      if (!joint_position_move_client.call(wam_jp_srv)) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      } else if (!wam_jp_srv.response.response) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      }
      first_check = false;
      prev_msg_time = current_msg_time;
    }
    if (rt_bag_msg != nullptr) {
      while ((current_time - prevTime).toSec() <
             (current_msg_time - prev_msg_time).toSec()) {  //wait until (current_msg_time - prev_msg_time) has passed.
        current_time = ros::Time::now();
      }
      prev_msg_time = current_msg_time;
      prevTime = current_time;
      rt_tp_pub.publish(rt_bag_msg);
    }
  }
  wam_bag.close();
}
void playToolVelocities(std::string bag_name, ros::Publisher rt_tv_pub,
          ros::ServiceClient joint_position_move_client) {
  rosbag::Bag wam_bag;
  wam_bag.open(bag_name);
  ros::Time current_time = ros::Time::now();
  ros::Time prevTime = current_time;
  ros::Time current_msg_time;
  ros::Time prev_msg_time;
  bool first_check = true;
  for (rosbag::MessageInstance const message_instance : rosbag::View(wam_bag)) {
    wam_interface::RTLinearandAngularVelocity::ConstPtr rt_bag_msg =
        message_instance.instantiate<wam_interface::RTLinearandAngularVelocity>();
    ros::Time current_time = ros::Time::now();
    current_msg_time = message_instance.getTime();
    if (first_check) { //move to start position at first check
      wam_interface::JointMove wam_jp_srv;
      sensor_msgs::JointState::ConstPtr start_joint_position = message_instance.instantiate<sensor_msgs::JointState>();
      wam_jp_srv.request.joint_state.position = start_joint_position->position;
      if (!joint_position_move_client.call(wam_jp_srv)) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      } else if (!wam_jp_srv.response.response) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      }
      first_check = false;
      prev_msg_time = current_msg_time;
    } else if (rt_bag_msg != nullptr) {
      while ((current_time - prevTime).toSec() <
             (current_msg_time - prev_msg_time).toSec()) {  //wait until (current_msg_time - prev_msg_time) has passed.
        current_time = ros::Time::now();
      }
      prev_msg_time = current_msg_time; 
      prevTime = current_time;
      rt_tv_pub.publish(*rt_bag_msg);
    }
  }
  wam_bag.close();
}
int getBagInfo(std::string ros_bag_name) {
  rosbag::Bag wam_bag;
  wam_bag.open(ros_bag_name);
  rosbag::View wam_bag_view(wam_bag);
  std::vector<const rosbag::ConnectionInfo *> connection_info = wam_bag_view.getConnections();
  std::string topic = connection_info.at(1)->topic; //get RT message topic, and use that to determine how the trajectory was recorded
  int option;
  if (topic.compare("/wam/RTJointPositionCMD") == 0) {
    ROS_INFO("Rosbag recorded using Joint Positions");
    option = 0;
  } else if (topic.compare("/wam/RTJointVelocityCMD") == 0) {
    ROS_INFO("Rosbag recorded using Joint Velocities");
    option = 3;
  } else if (topic.compare("/wam/RTCartPoseCMD") == 0) {
    ROS_INFO("Rosbag recorded using Cartesian Poses");
    option = 1;
  } else if (topic.compare("/wam/RTLinearandAngularVelocityCMD") == 0) {
    ROS_INFO("Rosbag recorded using Linear and Angular Velocities");
    option = 2;
  }
  wam_bag.close();
  return option;
}
void trajStatusCB(const std_msgs::Bool::ConstPtr& msg) {
  trajStatus = msg->data;
}

void monitorTrajStatus() {
  ros::NodeHandle n_;
  ros::Subscriber traj_status_sub = n_.subscribe("/wam/trajectoryStatus", 100, trajStatusCB);
  ros::Rate loop_rate(500);
  while (ros::ok()) {
    ros::spinOnce();
    loop_rate.sleep();
  }
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "wam_play");
  ros::NodeHandle n;
  trajStatus = true;
  std::string input;
  ros::Rate loop_rate(500);
  std::string ros_bag_name = "wam.bag";
  if (argc > 1) {
    ros_bag_name = argv[1];
  }
  ros_bag_name = "wam_rosbags/" + ros_bag_name;
  std::cout << "Name:" << ros_bag_name << std::endl;
  std::thread traj_status_thread(monitorTrajStatus);
  traj_status_thread.detach();
  int option = getBagInfo(ros_bag_name); //jp:0, tp: 1, tv: 2, jv: 3
  ROS_INFO("Press any key to start Playing");
  getline(std::cin, input);
  ROS_INFO("Press ctrl-c to stop Playing");
  switch (option) {
    case 0:
      playJointPositions(
          ros_bag_name,
          n.advertise<wam_interface::RTJointPositions>("/wam/RTJointPositionCMD", 100),
          n.serviceClient<wam_interface::JointMove>("/wam/moveToJointPosition"));
          break;
    case 1:
      playToolPoses(
          ros_bag_name,
          n.advertise<wam_interface::RTCartPose>("/wam/RTCartPoseCMD", 100),
          n.serviceClient<wam_interface::JointMove>("/wam/moveToJointPosition"));
          break;
    case 2:
      playToolVelocities(
          ros_bag_name,
          n.advertise<wam_interface::RTLinearandAngularVelocity>(
              "/wam/RTLinearandAngularVelocityCMD", 100),
          n.serviceClient<wam_interface::JointMove>("/wam/moveToJointPosition"));
          break;
    case 3:
      playJointVelocities(
          ros_bag_name,
          n.advertise<wam_interface::RTJointVelocities>("/wam/RTJointVelocityCMD", 100),
          n.serviceClient<wam_interface::JointMove>("/wam/moveToJointPosition"));
          break;
  }
  while (ros::ok()) {
    ros::spinOnce();
    loop_rate.sleep();
  }
}