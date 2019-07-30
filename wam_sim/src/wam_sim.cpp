#include <iostream>
#include <memory>
#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/joint_state.hpp"

// move to joint pose 1rad for all 4 joints
int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  auto node=rclcpp::Node::make_shared("wam_sim");
  auto publisher=node->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 100);

  sensor_msgs::msg::JointState jp;
  rclcpp::WallRate loop_rate(2);
  jp.name.push_back("q1");
  jp.position.push_back(1);

  jp.name.push_back("q2");
  jp.position.push_back(1);

  jp.name.push_back("q3");
  jp.position.push_back(1);

  jp.name.push_back("q4");
  jp.position.push_back(1);
  //RCLCPP_INFO(node->get_logger(), "Publishing: '%s'", jp.name.front().c_str());

  while (rclcpp::ok()) {
    publisher->publish(jp);
    rclcpp::spin_some(node);
    loop_rate.sleep();
  }

  rclcpp::shutdown();
  return 0;
}