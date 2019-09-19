#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <iostream>
#include "sensor_msgs/JointState.h"
#include "wam_msgs/RTJointPositions.h"
#include "std_msgs/Header.h"
#include <thread>
const double rate_limits = 0.25;

class Teach_and_Play {
 private:
  rosbag::Bag wam_bag;
  wam_msgs::RTJointPositions wam_jp;
  bool is_bag_open;
  std::string bag_name;
  bool teaching;
 public:
  void wam_joint_position_cb(const sensor_msgs::JointState::ConstPtr& msg);
  ros::Publisher rt_jp_pub;
  void start_teaching();
  void stop_teaching();
  void play();
  void play_();
  Teach_and_Play(std::string bag_name_, ros::Publisher rt_jp_pub_) {
    bag_name = bag_name_;
    rt_jp_pub = rt_jp_pub_;
    is_bag_open = false;
    teaching = false;
  }
};

void Teach_and_Play::wam_joint_position_cb(
    const sensor_msgs::JointState::ConstPtr& msg) {
  wam_jp.joint_states.resize(msg->position.size());
  wam_jp.rate_limits.resize(msg->position.size());
 // wam_jp.header.stamp = ros::Time::now();
  for (int i = 0; i < msg->position.size(); i++) {
    wam_jp.joint_states.at(i) = msg->position.at(i);
    wam_jp.rate_limits.at(i) = rate_limits;
  }
  if (is_bag_open) {
    wam_bag.write("/wam/RTJointPositionCMD", ros::Time::now(), wam_jp);
  }
}

void Teach_and_Play::start_teaching() {
  is_bag_open = true;
  wam_bag.open(bag_name, rosbag::bagmode::Write);
  teaching = true;
  ros::Rate loop_rate(250);
  while (ros::ok() && teaching) {
    ros::spinOnce();
    loop_rate.sleep();
  }
}

void Teach_and_Play::stop_teaching() {
  is_bag_open = false;
  wam_bag.close();
  teaching = false;
}

void Teach_and_Play::play() {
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
      firstCheck = false;
      prevMsgTime = currMsgTime;
    }
    if (i != nullptr) {
      while ((currTime - prevTime).toSec() < (currMsgTime - prevMsgTime).toSec()) {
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
  ros::init(argc, argv, "wam_teach_and_play");
  ros::NodeHandle n;
  ros::Rate loop_rate(250);
  Teach_and_Play teach_and_play("wam.bag", n.advertise<wam_msgs::RTJointPositions>("/wam/RTJointPositionCMD", 100));
  ros::Subscriber wam_jp_sub =
      n.subscribe("/joint_states", 100, &Teach_and_Play::wam_joint_position_cb, &teach_and_play);
  std::string input;
  ROS_INFO("Press any key to start Teaching");
  getline(std::cin, input);
  std::thread teachThread(&Teach_and_Play::start_teaching, &teach_and_play);
  teachThread.detach();
  ROS_INFO("Press any key to stop teaching");
  getline(std::cin, input);
  teach_and_play.stop_teaching();
  ROS_INFO("Press any key to start Playing");
  getline(std::cin, input);
  ROS_INFO("Press ctrl-c to stop Playing");
  teach_and_play.play();
  ros::spin();
}