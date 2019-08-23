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
#include "wam_srvs/srv/gravity_compensate.hpp"
#include "wam_srvs/srv/idle.hpp"
#include "wam_srvs/srv/move_to_home.hpp"
#include "wam_srvs/srv/hold_joint_position.hpp"
#include "wam_srvs/srv/hold_cart_orientation.hpp"
#include "wam_srvs/srv/hold_cart_position.hpp"
#include "wam_srvs/srv/hold_cart_pose.hpp"

using namespace std::chrono_literals;
const char zeroCalConfig4[] = "/etc/barrett/calibration_data/wam4/zerocal.conf";
const char zeroCalConfig7g[] = "/etc/barrett/calibration_data/wam7g/zerocal.conf";
const char zeroCalConfig7w[] = "/etc/barrett/calibration_data/wam7w/zerocal.conf";
bool gimbal;

template <size_t DOF>
std::vector<double> parseHomeData() {
  std::ifstream file;
  if ((int)DOF == 7) {
    if (gimbal) {
      file.open(zeroCalConfig7g);
    } else {
      file.open(zeroCalConfig7w);
    }
  } else {
    file.open(zeroCalConfig4);
  }
  std::vector<double> jpHome;
  jpHome.resize(DOF);
  if (file.is_open()) {
    std::string line;
    getline(file, line);
    line.erase(0, 9);
    line.erase(line.length() - 3, line.length() - 1);
    std::transform(line.begin(), line.end(), line.begin(),
                   [](char ch) { return ch == ',' ? ' ' : ch; });
    const char *cur = line.c_str();
    const char *next = cur;
    for (int i = 0; i < (int)DOF; ++i) {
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

template <size_t DOF>
class Wam_Services : public rclcpp::Node {
protected:
  rclcpp::Service<wam_srvs::srv::MoveToHome>::SharedPtr move_home_srv;
  rclcpp::Service<wam_srvs::srv::GravityCompensate>::SharedPtr gravity_comp_srv;
  rclcpp::Service<wam_srvs::srv::Idle>::SharedPtr idle_srv;
  rclcpp::Service<wam_srvs::srv::HoldJointPosition>::SharedPtr hold_joint_pos_srv;
  rclcpp::Service<wam_srvs::srv::HoldCartPosition>::SharedPtr hold_cart_pos_srv;
  rclcpp::Service<wam_srvs::srv::HoldCartOrientation>::SharedPtr hold_cart_orientation_srv;
  rclcpp::Service<wam_srvs::srv::HoldCartPose>::SharedPtr hold_pose_srv;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr jp_pub;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jp_sub;
  sensor_msgs::msg::JointState jp_msg;
  sensor_msgs::msg::JointState homeJointPos;
  sensor_msgs::msg::JointState currentJointPos;
  rclcpp::Clock::SharedPtr clock;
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
    homeJointPos.name.resize(DOF);
    homeJointPos.position.resize(DOF);
    currentJointPos.position.resize(DOF);
    currentJointPos.name.resize(DOF);
    std::vector<double> home = parseHomeData<DOF>();
    for (int i = 0; i < (int)DOF; i++) {
      jp_msg.name[i] = "q" + std::to_string(i+1);
      homeJointPos.name[i] = jp_msg.name[i];
      homeJointPos.position[i] = home[i];
      jp_msg.position[i] = homeJointPos.position[i];
      currentJointPos.name[i] = jp_msg.name[i];
    }
    jp_pub = this->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states", 100);
    jp_pub->publish(jp_msg);  // start simulation at home position
    auto moveHomeCB =
        [this](
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<wam_srvs::srv::MoveToHome::Request> req,
            std::shared_ptr<wam_srvs::srv::MoveToHome::Response> resp) -> void {
      (void)request_header;
      if (req->move_home == true) {
        RCLCPP_INFO(this->get_logger(), "Moving WAM Home");
        jp_pub->publish(homeJointPos);
        resp->response = true;
      }
    };
    auto gravityCompCB =
        [this](const std::shared_ptr<rmw_request_id_t> request_header,
               const std::shared_ptr<wam_srvs::srv::GravityCompensate::Request>
                   req,
               std::shared_ptr<wam_srvs::srv::GravityCompensate::Response> resp)
        -> void {
      (void)request_header;
      if (req->gravity_comp == true) {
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
      if (req->idle == true) {
        RCLCPP_INFO(this->get_logger(), "Idling WAM");
        jp_pub->publish(currentJointPos);
        resp->response = true;
      }
    };
   auto holdCP =
        [this](const std::shared_ptr<rmw_request_id_t> request_header,
               const std::shared_ptr<wam_srvs::srv::HoldCartPosition::Request> req,
               std::shared_ptr<wam_srvs::srv::HoldCartPosition::Response> resp) -> void {
      (void)request_header;
      if (req->hold == true) {
        RCLCPP_INFO(this->get_logger(), "Holding WAM Tool Position");
        jp_pub->publish(currentJointPos);  //idling
        resp->response = true;
      } else {
        RCLCPP_INFO(this->get_logger(), "Releasing WAM Tool Position hold");
       //do nothing
        resp->response = true;
      }
    };
    auto holdJP =
        [this](const std::shared_ptr<rmw_request_id_t> request_header,
               const std::shared_ptr<wam_srvs::srv::HoldJointPosition::Request> req,
               std::shared_ptr<wam_srvs::srv::HoldJointPosition::Response> resp) -> void {
      (void)request_header;
      if (req->hold == true) {
        RCLCPP_INFO(this->get_logger(), "Holding WAM Joint Positions");
        jp_pub->publish(currentJointPos); //idling
        resp->response = true;
      } else {
        RCLCPP_INFO(this->get_logger(), "Releasing WAM Joint Positions hold");
        //do nothing
        resp->response = true;
      }
    };
    auto holdCO =
        [this](
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<wam_srvs::srv::HoldCartOrientation::Request>
                req,
            std::shared_ptr<wam_srvs::srv::HoldCartOrientation::Response> resp)
        -> void {
      (void)request_header;
      if (req->hold == true) {
        RCLCPP_INFO(this->get_logger(), "Holding WAM Tool Orientation");
        jp_pub->publish(currentJointPos); //idling
        resp->response = true;
      } else {
        RCLCPP_INFO(this->get_logger(), "Releasing WAM Tool Orientation hold");
        //do nothing
        resp->response = true;
      }
    };
    auto holdPose =
        [this](const std::shared_ptr<rmw_request_id_t> request_header,
               const std::shared_ptr<wam_srvs::srv::HoldCartPose::Request> req,
               std::shared_ptr<wam_srvs::srv::HoldCartPose::Response> resp)
        -> void {
      (void)request_header;
      if (req->hold == true) {
        RCLCPP_INFO(this->get_logger(), "Holding WAM Tool Pose");
        jp_pub->publish(currentJointPos); //idling
        resp->response = true;
      } else {
        RCLCPP_INFO(this->get_logger(), "Releasing WAM Tool Pose hold");
        //do nothing
        resp->response = true;
      }
    };
    move_home_srv =
        create_service<wam_srvs::srv::MoveToHome>(mv_home_name, moveHomeCB);
    gravity_comp_srv = create_service<wam_srvs::srv::GravityCompensate>(
        gravity_comp_name, gravityCompCB);
    idle_srv = create_service<wam_srvs::srv::Idle>(idle_name, idleCB);
    hold_cart_pos_srv = create_service<wam_srvs::srv::HoldCartPosition>(
        "/wam/holdCartPosition", holdCP);
    hold_joint_pos_srv = create_service<wam_srvs::srv::HoldJointPosition>(
        "/wam/holdJointPosition", holdJP);
    hold_cart_orientation_srv = create_service<wam_srvs::srv::HoldCartOrientation>(
        "/wam/HoldCartOrientation", holdCO);
    hold_pose_srv = create_service<wam_srvs::srv::HoldCartPose>(
        "/wam/holdToolPose", holdPose);
  }
};

template <size_t DOF>
void Wam_Services<DOF>::subscribe_jp(
    const sensor_msgs::msg::JointState::SharedPtr msg) {
  for (int i = 0; i < (int)DOF; i++) {
      currentJointPos.name[i] = msg->name[i];
      currentJointPos.position[i] = msg->position[i];
  }
  
}
template <size_t DOF>
int wam_main() {
  auto node_srv = std::make_shared<Wam_Services<DOF>>(
      "/wam/moveHome", "/wam/gravityCompensate", "/wam/idle");
  while (rclcpp::ok()) {
    rclcpp::spin_some(node_srv);
  }
  rclcpp::shutdown();
  return 0;
}

int main(int argc, char **argv) {
 // const int DOF = 4;
  rclcpp::init(argc, argv);
  if (argc == 2) {
    gimbal = false;
     if (atoi(argv[1]) == 4) {
       std::cout << "Starting WAM Node with 4DOF Link" << std::endl;
       return wam_main<4>(argc, argv);
     } else {
       std::cout << "Starting WAM Node with 7DOF Link" << std::endl;
       wam_main<7>(argc, argv);
     }
  } else {
    gimbal = true;
    std::cout << "Starting WAM Node with Gimbals" << std::endl;
    return wam_main<7>(argc, argv);
  }
  return 0;
}