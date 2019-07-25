#include <iostream>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "wam_srvs/srv/movetohome.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node=rclcpp::Node::make_shared("testcallservice");
  auto client=node->create_client <wam_srvs::srv::Movetohome>("wam/MoveToHome");
  while (!client->wait_for_service(std::chrono::seconds(1))) {  //waits for service to appear
    if (!rclcpp::ok()) {  //error
      RCLCPP_ERROR(node->get_logger(), "Error! Client interrupted");
      return 1;
    }
    RCLCPP_INFO(node->get_logger(), "waiting for service to appear...");
  }
  auto request=std::make_shared <wam_srvs::srv::Movetohome::Request>();
  request->request=true;  
  auto result_future=client->async_send_request(request);
  if (rclcpp::spin_until_future_complete(node, result_future) != rclcpp::executor::FutureReturnCode::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(), "Error! Could not call service");
    return 1;
  }
  auto result=result_future.get();  //return response from service.
  rclcpp::shutdown();
  return 0;
}