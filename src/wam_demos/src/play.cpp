#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <iostream>
#include "sensor_msgs/JointState.h"
#include "std_msgs/Header.h"
#include "wam_msgs/RTJointPositions.h"
#include "wam_srvs/Idle.h"
#include "wam_srvs/JointMove.h"

void play(std::string bag_name, ros::Publisher rt_jp_pub,
          ros::ServiceClient move_to_jp_srv_client,
          ros::ServiceClient idle_srv) {
  rosbag::Bag wam_bag;
  wam_bag.open(bag_name);
  ros::Time currTime = ros::Time::now();
  ros::Time prevTime = currTime;
  ros::Time currMsgTime;
  ros::Time prevMsgTime;
  bool firstCheck = true;
  for (rosbag::MessageInstance const m : rosbag::View(wam_bag)) {
    wam_msgs::RTJointPositions::ConstPtr i =
        m.instantiate<wam_msgs::RTJointPositions>();
    ros::Time currTime = ros::Time::now();
    currMsgTime = m.getTime();
    if (firstCheck) {
      wam_srvs::JointMove wam_jp_srv;
      sensor_msgs::JointState wam_start_jp;
      wam_start_jp.position.resize(i->joint_states.size());
      for (int j = 0; j < i->joint_states.size(); j++) {
        wam_start_jp.position.at(j) = i->joint_states[j];
      }
      wam_jp_srv.request.joint_state = wam_start_jp;
      if (!move_to_jp_srv_client.call(wam_jp_srv)) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      } else if (!wam_jp_srv.response.response) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      }
      firstCheck = false;
      prevMsgTime = currMsgTime;
    }
    if (i != nullptr) {
      while ((currTime - prevTime).toSec() <
             (currMsgTime - prevMsgTime).toSec()) {
        currTime = ros::Time::now();
      }
      prevMsgTime = currMsgTime;
      prevTime = currTime;
      rt_jp_pub.publish(i);
    }
  }
  wam_bag.close();
}
int main(int argc, char** argv) {
  ros::init(argc, argv, "wam_play");
  ros::NodeHandle n;
  std::string input;
  ros::Rate loop_rate(250);
  std::string rosBagName = "wam.bag";
  if (argc > 1) {
    rosBagName = argv[1];
  }
  rosBagName = "wam_rosbags/" + rosBagName;
  ROS_INFO("Press any key to start Playing");
  getline(std::cin, input);
  ROS_INFO("Press ctrl-c to stop Playing");
  play(rosBagName,
       n.advertise<wam_msgs::RTJointPositions>("/wam/RTJointPositionCMD", 100),
       n.serviceClient<wam_srvs::JointMove>("/wam/moveToJointPosition"),
       n.serviceClient<wam_srvs::Idle>("/wam/idle"));
  while (ros::ok()) {
    ros::spinOnce();
    loop_rate.sleep();
  }
}