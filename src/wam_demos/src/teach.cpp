#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <iostream>
#include <thread>
#include <sys/stat.h>
#include "sensor_msgs/JointState.h"
#include "std_msgs/Header.h"
#include "wam_msgs/RTJointPositions.h"
#include "wam_srvs/JointMove.h"
#include "wam_srvs/Idle.h"

const double rate_limits = 0.25;

class Teach {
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
  Teach(std::string bag_name_, ros::Publisher rt_jp_pub_,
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

void Teach::wam_joint_position_cb(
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

void Teach::start_teaching() {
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

void Teach::stop_teaching() {
  is_bag_open = false;
  wam_bag.close();
  teaching = false;
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "wam_Teach");
  ros::NodeHandle n;
  ros::Rate loop_rate(250);
  mkdir("wam_rosbags", S_IRWXU | S_IRWXG | S_IROTH | S_IXOTH);
  std::string rosBagName = "wam.bag";
  if (argc > 1) {
    rosBagName = argv[1];
  }
  rosBagName = "wam_rosbags/" + rosBagName;
  Teach teach(
      rosBagName,
      n.advertise<wam_msgs::RTJointPositions>("/wam/RTJointPositionCMD", 100),
      n.serviceClient<wam_srvs::JointMove>("/wam/moveToJointPosition"),
      n.serviceClient<wam_srvs::Idle>("/wam/idle"));
  ros::Subscriber wam_jp_sub =
      n.subscribe("/joint_states", 100, &Teach::wam_joint_position_cb,
                  &teach);
  std::string input;
  ROS_INFO("Press any key to start Teaching");
  getline(std::cin, input);
  std::thread teachThread(&Teach::start_teaching, &teach);
  teachThread.detach();
  ROS_INFO("Press any key to stop teaching");
  getline(std::cin, input);
  teach.stop_teaching();
}