#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <iostream>
#include <thread>
#include "sensor_msgs/JointState.h"
#include "std_msgs/Header.h"
#include "wam_msgs/RTJointPositions.h"
#include "wam_srvs/JointMove.h"
#include "wam_srvs/Idle.h"

const double rate_limits = 0.25;

class Teach_and_Play {
 private:
  rosbag::Bag wam_bag;
  wam_msgs::RTJointPositions wam_jp;
  bool is_bag_open;
  std::string bag_name;
  bool teaching;
  ros::ServiceClient move_to_jp_srv_client;
  ros::ServiceClient idle_srv;
  ros::Publisher rt_jp_pub;

 public:
  void wam_joint_position_cb(const sensor_msgs::JointState::ConstPtr& msg);
  void start_teaching();
  void stop_teaching();
  void play();
  Teach_and_Play(std::string bag_name_, ros::Publisher rt_jp_pub_,
                 ros::ServiceClient move_to_jp_srv_client_,
                 ros::ServiceClient idle_srv_) {
    bag_name = bag_name_;
    rt_jp_pub = rt_jp_pub_;
    is_bag_open = false;
    teaching = false;
    idle_srv = idle_srv_;
    move_to_jp_srv_client = move_to_jp_srv_client_;
  }
};

void Teach_and_Play::wam_joint_position_cb(
    const sensor_msgs::JointState::ConstPtr& msg) {
  wam_jp.joint_states.resize(msg->position.size());
  wam_jp.rate_limits.resize(msg->position.size());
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
  wam_srvs::Idle idle_srv_call;
  idle_srv_call.request.idle = true;
  if (!idle_srv.call(idle_srv_call)) {
    ROS_ERROR("Could not idle WAM");
    exit(0);
  } else if (!idle_srv_call.response.response) {
    ROS_ERROR("Could not idle WAM");
    exit(0);
  }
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
      } else {
        ROS_INFO_STREAM("Moved WAM to Start Pose" << wam_jp_srv.response);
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
  ros::init(argc, argv, "wam_teach_and_play");
  ros::NodeHandle n;
  ros::Rate loop_rate(250);
  Teach_and_Play teach_and_play(
      "wam.bag",
      n.advertise<wam_msgs::RTJointPositions>("/wam/RTJointPositionCMD", 100),
      n.serviceClient<wam_srvs::JointMove>("/wam/moveToJointPosition"),
      n.serviceClient<wam_srvs::Idle>("/wam/idle"));
  ros::Subscriber wam_jp_sub =
      n.subscribe("/joint_states", 100, &Teach_and_Play::wam_joint_position_cb,
                  &teach_and_play);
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
  while (ros::ok()) {
    ros::spinOnce();
    loop_rate.sleep();
  }
}