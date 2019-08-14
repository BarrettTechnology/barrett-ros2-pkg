#include <iostream>
#include <memory>
#include <fstream>
#include <algorithm>
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "wam_srvs/srv/gravitycompensate.hpp"
#include "wam_srvs/srv/idle.hpp"
#include "wam_srvs/srv/movetohome.hpp"
#include "wam_srvs/srv/holdjp.hpp"
#include "wam_srvs/srv/holdco.hpp"
#include "wam_srvs/srv/holdcp.hpp"
#include "wam_srvs/srv/holdpose.hpp"

using namespace std::chrono_literals;
const char zeroCalConfig[] = "/etc/barrett/calibration_data/wam4/zerocal.conf";
int DOF = 4;

std::vector<double> parseHomeData() {
  std::ifstream file(zeroCalConfig);
  std::vector<double> jpHome;
  jpHome.resize(4);
  if (file.is_open()) {
    std::string line;
    getline(file, line);
    line.erase(0, 9);
    line.erase(line.length() - 3, line.length() - 1);
    std::transform(line.begin(), line.end(), line.begin(),
                   [](char ch) { return ch == ',' ? ' ' : ch; });
    const char *cur = line.c_str();
    const char *next = cur;
    for (int i = 0; i < DOF; ++i) {
      jpHome[i] = strtod(cur, (char **)&next);
      if (cur == next) {
        std::cout << "Error reading zerocal.conf file!" << std::endl;
      } else {
        cur = next;
      }
    }
  } else {
    std::cout << "Could not open file" << std::endl;
  }
  return jpHome;
}
class Wam_Services : public rclcpp::Node {
protected:
  rclcpp::Service<wam_srvs::srv::Movetohome>::SharedPtr mv_home_srv;
  rclcpp::Service<wam_srvs::srv::Gravitycompensate>::SharedPtr gravity_comp_srv;
  rclcpp::Service<wam_srvs::srv::Idle>::SharedPtr idle_srv;
  rclcpp::Service<wam_srvs::srv::Holdjp>::SharedPtr hold_jp_srv;
  rclcpp::Service<wam_srvs::srv::Holdcp>::SharedPtr hold_cp_srv;
  rclcpp::Service<wam_srvs::srv::Holdco>::SharedPtr hold_co_srv;
  rclcpp::Service<wam_srvs::srv::Holdpose>::SharedPtr hold_pose_srv;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr jp_pub;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jp_sub;
  sensor_msgs::msg::JointState jp_msg;
  sensor_msgs::msg::JointState homeJP;
  sensor_msgs::msg::JointState currentJP;
  void subscribe_jp(const sensor_msgs::msg::JointState::SharedPtr msg);
 public:
  explicit Wam_Services(const std::string &mv_home_name,
                        const std::string &gravity_comp_name,
                        const std::string &idle_name)
      : Node("wam_node") {
    jp_sub = this->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 100,
        std::bind(&Wam_Services::subscribe_jp, this, std::placeholders::_1));
    jp_msg.name.resize(DOF);
    jp_msg.position.resize(DOF);
    homeJP.name.resize(DOF);
    homeJP.position.resize(DOF);
    currentJP.position.resize(DOF);
    currentJP.name.resize(DOF);
    std::vector<double> home = parseHomeData();
    for (int i = 0; i < DOF; i++) {
      jp_msg.name[i] = "q" + std::to_string(i+1);
      homeJP.name[i] = jp_msg.name[i];
      homeJP.position[i] = home[i];
      jp_msg.position[i] = homeJP.position[i];
      currentJP.name[i] = jp_msg.name[i];
    }
    jp_pub = this->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states", 100);
    jp_pub->publish(jp_msg);  // start simulation at home position
    auto moveHomeCB =
        [this](
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<wam_srvs::srv::Movetohome::Request> req,
            std::shared_ptr<wam_srvs::srv::Movetohome::Response> resp) -> void {
      (void)request_header;
      if (req->request == true) {
        RCLCPP_INFO(this->get_logger(), "Moving WAM Home");
        jp_pub->publish(homeJP);
        resp->response = true;
      }
    };
    auto gravityCompCB =
        [this](const std::shared_ptr<rmw_request_id_t> request_header,
               const std::shared_ptr<wam_srvs::srv::Gravitycompensate::Request>
                   req,
               std::shared_ptr<wam_srvs::srv::Gravitycompensate::Response> resp)
        -> void {
      (void)request_header;
      if (req->request == true) {
        RCLCPP_INFO(this->get_logger(), "Gravity Compensation turned on");
        // do nothing
        resp->response = true;
      } else {
        RCLCPP_INFO(this->get_logger(), "Gravity Compensation turned off");
        // do nothing
        resp->response = true;
      }
    };
    auto idleCB =
        [this](const std::shared_ptr<rmw_request_id_t> request_header,
               const std::shared_ptr<wam_srvs::srv::Idle::Request> req,
               std::shared_ptr<wam_srvs::srv::Idle::Response> resp) -> void {
      (void)request_header;
      if (req->request == true) {
        RCLCPP_INFO(this->get_logger(), "Idling WAM");
        jp_pub->publish(currentJP);
        resp->response = true;
      }
    };
    mv_home_srv =
        create_service<wam_srvs::srv::Movetohome>(mv_home_name, moveHomeCB);
    gravity_comp_srv = create_service<wam_srvs::srv::Gravitycompensate>(
        gravity_comp_name, gravityCompCB);
    idle_srv = create_service<wam_srvs::srv::Idle>(idle_name, idleCB);
  }
};

void Wam_Services::subscribe_jp(
    const sensor_msgs::msg::JointState::SharedPtr msg) {
  for (int i = 0; i < DOF; i++) {
      currentJP.name[i] = msg->name[i];
      currentJP.position[i] = msg->position[i];
  }
  
}
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node_srv = std::make_shared<Wam_Services>(
      "/wam/moveHome", "/wam/gravityCompensate", "/wam/idle");
  while (rclcpp::ok()) {
    rclcpp::spin_some(node_srv);
  }
  rclcpp::shutdown();
  return 0;
}