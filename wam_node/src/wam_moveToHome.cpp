#include <iostream>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "wam_srvs/srv/movetohome.hpp"
#include <barrett/systems.h>
#include <barrett/products/product_manager.h>
#include <barrett/standard_main_function.h>
using namespace barrett;
::barrett::ProductManager pm;

void moveWamHome(){
  if (pm.foundWam4()){
    pm.getWam4()->moveHome();
  } else if (pm.foundWam7()) {
    pm.getWam4()->moveHome();
  }
}

void moveWamHomeCB(const std::shared_ptr<rmw_request_id_t> request_header,
                   const std::shared_ptr<wam_srvs::srv::Movetohome::Request> home_req,
                   std::shared_ptr<wam_srvs::srv::Movetohome::Response> home_resp){
  (void) request_header;
  if (home_req->request == true) {
    std::cout << "Moving WAM Home" << std::endl;
    moveWamHome();
    home_resp->response = true; //indicate that wam successfully moved home
  }
}

template<size_t DOF>
int wam_main(int argc, char** argv, ProductManager& pm, systems::Wam<DOF>& wam) {
  BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("wam_node");
  node->create_service<wam_srvs::srv::Movetohome>("wam/MoveHome", moveWamHomeCB);
  auto jp_pub = node->create_publisher<sensor_msgs::msg::JointState>("/joint_states",100);
  jp_type js;
  while (rclcpp::ok()){
    sensor_msgs::msg::JointState jp;
    js = wam.getJointPositions();
    jp.name.push_back("q1");
    jp.position.push_back(js(0));
    jp.name.push_back("q2");
    jp.position.push_back(js(1));
    jp.name.push_back("q3");
    jp.position.push_back(js(2));
    jp.name.push_back("q4");
    jp.position.push_back(js(3));
    jp_pub->publish(jp);
    rclcpp::spin_some(node);
  }
  //rclcpp::spin(node);
  //rclcpp::shutdown();
	pm.getSafetyModule()->waitForMode(SafetyModule::IDLE);
  return 0;
}
