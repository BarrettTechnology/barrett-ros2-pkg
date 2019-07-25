#include <iostream>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "wam_srvs/srv/movetohome.hpp"

class MoveHome : public rclcpp::Node {
  private:
    sensor_msgs::msg::JointState jp;
    rclcpp::Service<wam_srvs::srv::Movetohome>::SharedPtr ser;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 100);
    void publish_wam(); //publisher
  public: 
    //callback function for the service
    explicit MoveHome(const std::string & ser_name) : Node("wam_moveToHome") {
      auto callback = [this](const std::shared_ptr<rmw_request_id_t> request_header, 
                             const std::shared_ptr<wam_srvs::srv::Movetohome::Request> home_req, 
                             std::shared_ptr<wam_srvs::srv::Movetohome::Response> home_resp)->void {
        (void) request_header;
        if (home_req->request == true) {
          RCLCPP_INFO(this->get_logger(), "Moving WAM Home");
          publish_wam();
          home_resp->response = true; //indicate that wam successfully moved home
        }
      };
      ser = create_service<wam_srvs::srv::Movetohome>(ser_name, callback);
    }
};

void MoveHome::publish_wam() {
    //hardcoded home pose for 4 DOF WAM. Need to add this for a 7 DOF as well
    jp.name.push_back("q1");
    jp.position.push_back(0.00032871);

    jp.name.push_back("q2");
    jp.position.push_back(-2.00092);

    jp.name.push_back("q3");
    jp.position.push_back(0.000410509);

    jp.name.push_back("q4");
    jp.position.push_back(3.12949);
    pub->publish(jp);
  }

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MoveHome>("wam/MoveToHome");
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}