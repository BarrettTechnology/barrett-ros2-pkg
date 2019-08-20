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
const char zeroCalConfig[] = "/etc/barrett/calibration_data/wam4/zerocal.conf";
int DOF = 4;

std::vector<double> parseHomeData() {
  std::ifstream file(zeroCalConfig);
  std::vector<double> jpHome;
  jpHome.resize(4);
  if (file.is_open()) {
    std::string line;
    getline(file, line);
    std::stringstream ss(line);
    line.erase(0, 9);
    line.erase(line.length() - 3, line.length() - 1);
    std::transform(line.begin(), line.end(), line.begin(),
                   [](char ch) { return ch == ',' ? ' ' : ch; });
    std::cout << line << std::endl;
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
  for (int i = 0; i < DOF; i++) {
    std::cout << jpHome[i] << std::endl;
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
  //rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr cp_pub;
  //rclcpp::Publisher<geometry_msgs::msg::Quaternion>::SharedPtr co_pub;
  geometry_msgs::msg::Point cp;
  geometry_msgs::msg::Quaternion co;
  sensor_msgs::msg::JointState jp_msg;
  void publish_jp();
  void publish_cp();
  void publish_co();
public:
  explicit Wam_Services(
                        const std::string &mv_home_name,
                        const std::string &gravity_comp_name,
                        const std::string &idle_name)
      : Node("wam_node") {

    jp_msg.name.resize(DOF);
    jp_msg.position.resize(DOF);
    for (int i = 0; i < DOF; i++) {
        jp_msg.name[i] = "q" + std::to_string(i);    
    }
    jp_pub = this->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states", 100);
    jp_
    auto moveHomeCB =
        [this](
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<wam_srvs::srv::Movetohome::Request> req,
            std::shared_ptr<wam_srvs::srv::Movetohome::Response> resp) -> void {
      (void)request_header;
      if (req->request == true) {
        RCLCPP_INFO(this->get_logger(), "Moving WAM Home");
        std::vector<double> jpHome = parseHomeData();
        for (int i = 0; i < DOF; i++) {
            jpHome[i];
        }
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
       //do nothing
        resp->response = true;
      } else {
        RCLCPP_INFO(this->get_logger(), "Gravity Compensation turned off");
        //do nothing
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
       // this->wam.idle(); //have to stop contollers here
        resp->response = true;
      }
    };
    auto holdCP =
        [this](const std::shared_ptr<rmw_request_id_t> request_header,
               const std::shared_ptr<wam_srvs::srv::Holdcp::Request> req,
               std::shared_ptr<wam_srvs::srv::Holdcp::Response> resp) -> void {
      (void)request_header;
      if (req->request == true) {
        RCLCPP_INFO(this->get_logger(), "Holding WAM Tool Position");
       // this->wam.moveTo(wam.getToolPosition());    //stay at current tool pose
        resp->response = true;
      } else {
        RCLCPP_INFO(this->get_logger(), "Releasing WAM Tool Position hold");
      //  this->wam.idle();
        resp->response = true;
      }
    };
    auto holdJP =
        [this](const std::shared_ptr<rmw_request_id_t> request_header,
               const std::shared_ptr<wam_srvs::srv::Holdjp::Request> req,
               std::shared_ptr<wam_srvs::srv::Holdjp::Response> resp) -> void {
      (void)request_header;
      if (req->request == true) {
        RCLCPP_INFO(this->get_logger(), "Holding WAM Joint Positions");
       // this->wam.moveTo(wam.getJointPositions());
        resp->response = true;  //stay at current jp
      } else {
        RCLCPP_INFO(this->get_logger(), "Releasing WAM Joint Positions hold");
       // this->wam.idle();
        resp->response = true;
      }
    };
    auto holdCO =
        [this](const std::shared_ptr<rmw_request_id_t> request_header,
               const std::shared_ptr<wam_srvs::srv::Holdco::Request> req,
               std::shared_ptr<wam_srvs::srv::Holdco::Response> resp) -> void {
      (void)request_header;
      if (req->request == true) {
        RCLCPP_INFO(this->get_logger(), "Holding WAM Tool Orientation");
       // this->wam.moveTo(wam.getToolOrientation());  //stay at current tool orientation
        resp->response = true;
      } else {
        RCLCPP_INFO(this->get_logger(), "Releasing WAM Tool Orientation hold");
       // this->wam.idle();
        resp->response = true;
      }
    };
    auto holdPose =
        [this](
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<wam_srvs::srv::Holdpose::Request> req,
            std::shared_ptr<wam_srvs::srv::Holdpose::Response> resp) -> void {
      (void)request_header;
      if (req->request == true) {
        RCLCPP_INFO(this->get_logger(), "Holding WAM Tool Pose");
      //  this->wam.moveTo(wam.getToolPose());
        resp->response = true;
      } else {  //stay at current pose
        RCLCPP_INFO(this->get_logger(), "Releasing WAM Tool Pose hold");
      //  this->wam.idle();
        resp->response = true;
      }
    };
    mv_home_srv =
        create_service<wam_srvs::srv::Movetohome>(mv_home_name, moveHomeCB);
    gravity_comp_srv = create_service<wam_srvs::srv::Gravitycompensate>(
        gravity_comp_name, gravityCompCB);
    idle_srv = create_service<wam_srvs::srv::Idle>(idle_name, idleCB);
    hold_cp_srv =
        create_service<wam_srvs::srv::Holdcp>("/wam/HoldCartPosition", holdCP);
    hold_jp_srv =
        create_service<wam_srvs::srv::Holdjp>("/wam/HoldJointPosition", holdJP);
    hold_co_srv = create_service<wam_srvs::srv::Holdco>(
        "/wam/HoldCartOrientation", holdCO);
    hold_pose_srv =
        create_service<wam_srvs::srv::Holdpose>("/wam/HoldPose", holdPose);
  }
};

class Wam_Publisher : public rclcpp::Node {
protected:
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr jp_pub;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr cp_pub;
  rclcpp::Publisher<geometry_msgs::msg::Quaternion>::SharedPtr co_pub;
  geometry_msgs::msg::Point cp;
  geometry_msgs::msg::Quaternion co;
  sensor_msgs::msg::JointState jp;
  rclcpp::TimerBase::SharedPtr timer_jp, timer_cp, timer_co;
  void publish_jp();
  void publish_cp();
  void publish_co();

public:
  explicit Wam_Publisher()
      : Node("wam_publisher") {
    jp_pub = this->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states", 100);
    cp_pub = this->create_publisher<geometry_msgs::msg::Point>(
        "/wam/ToolPosition", 100);
    co_pub = this->create_publisher<geometry_msgs::msg::Quaternion>(
        "/wam/ToolOrientation", 100);
    jp.name.resize(DOF);
    for (int i = 0; i < (int)DOF; i++) {
      jp.name.at(i) = "q" + std::to_string(i+1);
    }
    timer_jp = this->create_wall_timer(
        2ms, std::bind(&Wam_Publisher::publish_jp, this));
    timer_cp = this->create_wall_timer(
        2ms, std::bind(&Wam_Publisher::publish_cp, this));
    timer_co = this->create_wall_timer(
        2ms, std::bind(&Wam_Publisher::publish_co, this));
  }
};

void Wam_Publisher::publish_jp() {
  //js = wam.getJointPositions();
  jp.position.resize(DOF);
  jp.velocity.resize(DOF);
  //jv = wam.getJointVelocities();
  for (int i = 0; i < (int)DOF; i++) {
   // jp.position.at(i) = js(i);
   // jp.velocity.at(i) = jv(i);
  }
  jp_pub->publish(jp);
}
void Wam_Publisher::publish_cp() {
 // wam_tool_posistion = wam.getToolPosition();
 // cp.x = wam_tool_posistion(0);
 // cp.y = wam_tool_posistion(1);
 // cp.z = wam_tool_posistion(2);
 // cp_pub->publish(cp);
}
void Wam_Publisher::publish_co() {
 // wam_tool_orientation = wam.getToolOrientation();
 // co.w = wam_tool_orientation.w();
 // co.x = wam_tool_orientation.x();
 // co.y = wam_tool_orientation.y();
  //co.z = wam_tool_orientation.z();
  //co_pub->publish(co);
}
class Wam_Subscriber : public rclcpp::Node {

private:
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jp_sub;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr cp_sub;
  rclcpp::Subscription<geometry_msgs::msg::Quaternion>::SharedPtr co_sub;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr jp_trajectory_sub;
  void subscribe_jp(const sensor_msgs::msg::JointState::SharedPtr msg);
  void subscribe_cp(const geometry_msgs::msg::Point::SharedPtr msg);
  void subscribe_co(const geometry_msgs::msg::Quaternion::SharedPtr msg);
  void subscribe_jp_traj(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg);

public:
  explicit Wam_Subscriber()
      : Node("wam_subscriber") {
    jp_sub = this->create_subscription<sensor_msgs::msg::JointState>(
        "/wam/moveToJointPosition", 100,
        std::bind(&Wam_Subscriber::subscribe_jp, this, std::placeholders::_1));
    cp_sub = this->create_subscription<geometry_msgs::msg::Point>(
        "/wam/moveToCartPosition", 100,
        std::bind(&Wam_Subscriber::subscribe_cp, this, std::placeholders::_1));
    co_sub = this->create_subscription<geometry_msgs::msg::Quaternion>(
        "/wam/moveToCartOrientation", 100,
        std::bind(&Wam_Subscriber::subscribe_co, this, std::placeholders::_1));
    jp_trajectory_sub =
        this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
            "/wam/jointTrajectory", 100,
            std::bind(&Wam_Subscriber::subscribe_jp_traj, this,
                      std::placeholders::_1));
  }
};

void Wam_Subscriber::subscribe_jp(
    const sensor_msgs::msg::JointState::SharedPtr msg) {
  if (msg->position.size() == DOF) {
    for (int i = 0; i < (int)DOF; i++) {
     
    }
   // std::cout << "Moving WAM To Joint Position " << jp << std::endl;
   // wam.moveTo(jp);
  } else {
    RCLCPP_ERROR(this->get_logger(), "Error! Please use %d Joint Positions",
                 DOF);
  }
}

void Wam_Subscriber::subscribe_cp(
    const geometry_msgs::msg::Point::SharedPtr msg) {
  //cp(0) = msg->x;
 // cp(1) = msg->y;
 // cp(2) = msg->z;
  //std::cout << "Moving WAM To Cartesian Position " << cp << std::endl;
  //wam.moveTo(cp);
}

void Wam_Subscriber::subscribe_co(
    const geometry_msgs::msg::Quaternion::SharedPtr msg) {
//  co.x() = msg->x;
 // co.y() = msg->y;
  //co.z() = msg->z;
  //co.w() = msg->w;
  //std::cout << "Moving WAM To Tool Orientation: [" << co.x() << ", " << co.y()
  //          << ", " << co.z() << ", " << co.w() << "]" << std::endl;
  //wam.moveTo(co);
}

void Wam_Subscriber::subscribe_jp_traj(
    const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
  trajectory_msgs::msg::JointTrajectoryPoint point;
  for (int p = 0; p < (int)msg->points.size(); p++) {
    point = msg->points[p];
    if (point.positions.size() == (int)DOF) {
      for (int i = 0; i < (int)DOF; i++) {
      //  jp(i) = point.positions[i];
      }
     // wam.moveTo(jp);
    } else {
      RCLCPP_ERROR(this->get_logger(), "Error! Please use %d Joint Positions",
                   DOF);
    }
  }
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
 // auto node_pub = std::make_shared<Wam_Publisher>();
  auto node_srv = std::make_shared<Wam_Services>(
      "/wam/moveHome", "/wam/gravityCompensate", "/wam/idle");
 // auto node_sub = std::make_shared<Wam_Subscriber>();
  while (rclcpp::ok()) {
 //   rclcpp::spin_some(node_pub);
    rclcpp::spin_some(node_srv);
 //   rclcpp::spin_some(node_sub);
  }
  rclcpp::shutdown();
  return 0;
}