#include <iostream>
#include <memory>
#include <stdlib.h> //for rand()
#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/joint_state.hpp"

//function to get a random joint pose within the specified joint limits
float GetRandPose(float lower, float upper) {
  float rand_val=((float) rand()) / (float) RAND_MAX; //generatea random number between 0 and 1
  return (lower + (rand_val * (upper-lower))); //return a float between lower and upper
}

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  auto node=rclcpp::Node::make_shared("wam_sim");
  auto publisher=node->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 100);

  sensor_msgs::msg::JointState jp;
  rclcpp::WallRate loop_rate(2);
  jp.name.push_back("q1"); //at(0)
  jp.position.push_back(1);

  jp.name.push_back("q2"); //at(1)
  jp.position.push_back(1);

  jp.name.push_back("q3"); //at(2)
  jp.position.push_back(1);

  jp.name.push_back("q4"); //at(3)
  jp.position.push_back(1);

  //following jp's are for 7 DOF
  //jp.name.push_back("q5");//at(4)
  //jp.position.push_back(1);

  //jp.name.push_back("q6");//at(5)
  //jp.position.push_back(1);

  //jp.name.push_back("q7");//at(6)
  //jp.position.push_back(1);


  while (rclcpp::ok()) {
    //set joint poses to random values within the specified joint limits. Joint limits for WAM sourced from https://support.barrett.com/wiki/WAM/KinematicsJointRangesConversionFactors


    jp.position.at(0)=GetRandPose(-2.6, 2.6);
    jp.position.at(1)=GetRandPose(-2.0, 2.0);
    jp.position.at(2)=GetRandPose(-2.8, 2.8);
    jp.position.at(3)=GetRandPose(-0.9, 3.1);
    //jp.position.at(4) = GetRandPose(-4.76,1.24); 
    //jp.position.at(5) = GetRandPose(-1.6,1.6);
    //jp.position.at(6) = GetRandPose(-3.0,3.0);

    publisher->publish(jp);
    rclcpp::spin_some(node);
    loop_rate.sleep();
  }

  rclcpp::shutdown();
  return 0;
}