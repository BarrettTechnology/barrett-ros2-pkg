#include <iostream>
#include <memory>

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

#include <barrett/products/product_manager.h>
#include <barrett/standard_main_function.h>
#include <barrett/systems.h>
#include <barrett/systems/wam.h>
#include <chrono>
using namespace std::chrono_literals;
using namespace barrett;

template <size_t DOF>
class Wam_Services : public rclcpp::Node {
protected:
  rclcpp::Service<wam_srvs::srv::MoveToHome>::SharedPtr mv_home_srv;
  rclcpp::Service<wam_srvs::srv::GravityCompensate>::SharedPtr gravity_comp_srv;
  rclcpp::Service<wam_srvs::srv::Idle>::SharedPtr idle_srv;
  rclcpp::Service<wam_srvs::srv::HoldJointPosition>::SharedPtr hold_joint_pos_srv;
  rclcpp::Service<wam_srvs::srv::HoldCartPosition>::SharedPtr hold_cart_pos_srv;
  rclcpp::Service<wam_srvs::srv::HoldCartOrientation>::SharedPtr hold_cart_orientation_srv;
  rclcpp::Service<wam_srvs::srv::HoldCartPose>::SharedPtr hold_pose_srv;
  systems::Wam<DOF> &wam;

public:
  explicit Wam_Services(systems::Wam<DOF> &wam_,
                        const std::string &mv_home_name,
                        const std::string &gravity_comp_name,
                        const std::string &idle_name)
      : Node("wam_node"), wam(wam_) {
    auto moveHomeCB =
        [this](
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<wam_srvs::srv::MoveToHome::Request> req,
            std::shared_ptr<wam_srvs::srv::MoveToHome::Response> resp) -> void {
      (void)request_header;
      if (req->move_home == true) {
        RCLCPP_INFO(this->get_logger(), "Moving WAM Home");
        this->wam.moveHome();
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
        this->wam.gravityCompensate();
        resp->response = true;
      } else {
        RCLCPP_INFO(this->get_logger(), "Gravity Compensation turned off");
        this->wam.gravityCompensate(false);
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
        this->wam.idle();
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
        this->wam.moveTo(wam.getToolPosition());
        resp->response = true;
      } else {
        RCLCPP_INFO(this->get_logger(), "Releasing WAM Tool Position hold");
        this->wam.idle();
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
        this->wam.moveTo(wam.getJointPositions());
        resp->response = true;
      } else {
        RCLCPP_INFO(this->get_logger(), "Releasing WAM Joint Positions hold");
        this->wam.idle();
        resp->response = true;
      }
    };
    auto holdCO =
        [this](const std::shared_ptr<rmw_request_id_t> request_header,
               const std::shared_ptr<wam_srvs::srv::HoldCartOrientation::Request> req,
               std::shared_ptr<wam_srvs::srv::HoldCartOrientation::Response> resp) -> void {
      (void)request_header;
      if (req->hold == true) {
        RCLCPP_INFO(this->get_logger(), "Holding WAM Tool Orientation");
        this->wam.moveTo(wam.getToolOrientation());
        resp->response = true;
      } else {
        RCLCPP_INFO(this->get_logger(), "Releasing WAM Tool Orientation hold");
        this->wam.idle();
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
        this->wam.moveTo(wam.getToolPose());
        resp->response = true;
      } else {
        RCLCPP_INFO(this->get_logger(), "Releasing WAM Tool Pose hold");
        this->wam.idle();
        resp->response = true;
      }
    };
    mv_home_srv =
        create_service<wam_srvs::srv::MoveToHome>(mv_home_name, moveHomeCB);
    gravity_comp_srv = create_service<wam_srvs::srv::GravityCompensate>(
        gravity_comp_name, gravityCompCB);
    idle_srv = create_service<wam_srvs::srv::Idle>(idle_name, idleCB);
    hold_cart_pos_srv = create_service<wam_srvs::srv::HoldCartPosition>(
        "/wam/holdCartPosition", holdCP);
    hold_joint_pos_srv = create_service<wam_srvs::srv::HoldJointPosition>(
        "/wam/holdJointPosition", holdJP);
    hold_cart_orientation_srv =
        create_service<wam_srvs::srv::HoldCartOrientation>(
            "/wam/HoldCartOrientation", holdCO);
    hold_pose_srv = create_service<wam_srvs::srv::HoldCartPose>(
        "/wam/holdToolPose", holdPose);
  }
};

template <size_t DOF>
class Wam_Publisher : public rclcpp::Node {
  BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);

protected:
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr jp_pub;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr cp_pub;
  rclcpp::Publisher<geometry_msgs::msg::Quaternion>::SharedPtr co_pub;
  // Libbarrett
  systems::Wam<DOF> &wam;
  cp_type wam_tool_posistion;
  Eigen::Quaterniond wam_tool_orientation;
  jp_type js;
  jv_type jv;
  // ROS2 messages
  geometry_msgs::msg::Point cp;
  geometry_msgs::msg::Quaternion co;
  sensor_msgs::msg::JointState jp;
  rclcpp::TimerBase::SharedPtr timer_jp, timer_cp, timer_co;
  void publish_jp();
  void publish_cp();
  void publish_co();

public:
  explicit Wam_Publisher(systems::Wam<DOF> &wam_)
      : Node("wam_publisher"), wam(wam_) {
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

template<size_t DOF>
void Wam_Publisher<DOF>::publish_jp() {
  js = wam.getJointPositions();
  jp.position.resize(DOF);
  jp.velocity.resize(DOF);
  jv = wam.getJointVelocities();
  for (int i = 0; i < (int)DOF; i++) {
    jp.position.at(i) = js(i);
    jp.velocity.at(i) = jv(i);
  }
  jp_pub->publish(jp);
}
template<size_t DOF>
void Wam_Publisher<DOF>::publish_cp() {
  wam_tool_posistion = wam.getToolPosition();
  cp.x = wam_tool_posistion(0);
  cp.y = wam_tool_posistion(1);
  cp.z = wam_tool_posistion(2);
  cp_pub->publish(cp);
}
template <size_t DOF>
void Wam_Publisher<DOF>::publish_co() {
  wam_tool_orientation = wam.getToolOrientation();
  co.w = wam_tool_orientation.w();
  co.x = wam_tool_orientation.x();
  co.y = wam_tool_orientation.y();
  co.z = wam_tool_orientation.z();
  co_pub->publish(co);
}
template<size_t DOF>
class Wam_Subscriber : public rclcpp::Node {
  BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);

private:
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jp_sub;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr cp_sub;
  rclcpp::Subscription<geometry_msgs::msg::Quaternion>::SharedPtr co_sub;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr jp_trajectory_sub;
  void subscribe_jp(const sensor_msgs::msg::JointState::SharedPtr msg);
  void subscribe_cp(const geometry_msgs::msg::Point::SharedPtr msg);
  void subscribe_co(const geometry_msgs::msg::Quaternion::SharedPtr msg);
  void subscribe_jp_traj(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg);
  systems::Wam<DOF> &wam;
  jp_type jp;
  cp_type cp;
  Eigen::Quaterniond co;

public:
  explicit Wam_Subscriber(systems::Wam<DOF> &wam_)
      : Node("wam_subscriber"), wam(wam_) {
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

template<size_t DOF>
void Wam_Subscriber<DOF>::subscribe_jp(
    const sensor_msgs::msg::JointState::SharedPtr msg) {
  if (msg->position.size() == DOF) {
    for (int i = 0; i < (int)DOF; i++) {
      jp(i) = msg->position.at(i);
    }
    std::cout << "Moving WAM To Joint Position " << jp << std::endl;
    wam.moveTo(jp);
  } else {
    RCLCPP_ERROR(this->get_logger(), "Error! Please use %d Joint Positions",
                 DOF);
  }
}

template<size_t DOF>
void Wam_Subscriber<DOF>::subscribe_cp(
    const geometry_msgs::msg::Point::SharedPtr msg) {
  cp(0) = msg->x;
  cp(1) = msg->y;
  cp(2) = msg->z;
  std::cout << "Moving WAM To Cartesian Position " << cp << std::endl;
  wam.moveTo(cp);
}

template<size_t DOF>
void Wam_Subscriber<DOF>::subscribe_co(
    const geometry_msgs::msg::Quaternion::SharedPtr msg) {
  co.x() = msg->x;
  co.y() = msg->y;
  co.z() = msg->z;
  co.w() = msg->w;
  std::cout << "Moving WAM To Tool Orientation: [" << co.x() << ", " << co.y()
            << ", " << co.z() << ", " << co.w() << "]" << std::endl;
  wam.moveTo(co);
}

template<size_t DOF>
void Wam_Subscriber<DOF>::subscribe_jp_traj(
    const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
  trajectory_msgs::msg::JointTrajectoryPoint point;
  for (int p = 0; p < (int)msg->points.size(); p++) {
    point = msg->points[p];
    if (point.positions.size() == (int)DOF) {
      for (int i = 0; i < (int)DOF; i++) {
        jp(i) = point.positions[i];
      }
      wam.moveTo(jp);
    } else {
      RCLCPP_ERROR(this->get_logger(), "Error! Please use %d Joint Positions",
                   DOF);
    }
  }
}

template<size_t DOF>
int wam_main(int argc, char **argv, ProductManager &pm,
             systems::Wam<DOF> &wam) {
  BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);
  rclcpp::init(argc, argv);
  auto node_pub = std::make_shared<Wam_Publisher<DOF>>(wam);
  auto node_srv = std::make_shared<Wam_Services<DOF>>(
      wam, "/wam/moveHome", "/wam/gravityCompensate", "/wam/idle");
  auto node_sub = std::make_shared<Wam_Subscriber<DOF>>(wam);
  while (rclcpp::ok() &&
         pm.getSafetyModule()->getMode() == SafetyModule::ACTIVE) {
    rclcpp::spin_some(node_pub);
    rclcpp::spin_some(node_srv);
    rclcpp::spin_some(node_sub);
  }
  pm.getSafetyModule()->waitForMode(SafetyModule::IDLE);
  rclcpp::shutdown();
  return 0;
}
