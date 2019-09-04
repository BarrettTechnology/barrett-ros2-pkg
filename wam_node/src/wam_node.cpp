#include <iostream>
#include <memory>
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/pose.hpp"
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
#include "wam_srvs/srv/joint_move.hpp"
#include "wam_srvs/srv/cart_position_move.hpp"
#include "wam_srvs/srv/joint_trajectory_move.hpp"
#include "wam_srvs/srv/cart_pose_move.hpp"
#include "wam_srvs/srv/cart_orientation_move.hpp"
#include <barrett/products/product_manager.h>
#include <barrett/standard_main_function.h>
#include <barrett/systems.h>
#include <barrett/systems/wam.h>
#include <chrono>
using namespace std::chrono_literals;
using namespace barrett;

template <size_t DOF>
class Wam_Services : public rclcpp::Node {
  BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);
protected:
  rclcpp::Service<wam_srvs::srv::MoveToHome>::SharedPtr mv_home_srv;
  rclcpp::Service<wam_srvs::srv::GravityCompensate>::SharedPtr gravity_comp_srv;
  rclcpp::Service<wam_srvs::srv::Idle>::SharedPtr idle_srv;
  rclcpp::Service<wam_srvs::srv::HoldJointPosition>::SharedPtr hold_joint_pos_srv;
  rclcpp::Service<wam_srvs::srv::HoldCartPosition>::SharedPtr hold_cart_pos_srv;
  rclcpp::Service<wam_srvs::srv::HoldCartOrientation>::SharedPtr hold_cart_orientation_srv;
  rclcpp::Service<wam_srvs::srv::HoldCartPose>::SharedPtr hold_pose_srv;
  rclcpp::Service<wam_srvs::srv::JointMove>::SharedPtr joint_pos_move_srv;
  rclcpp::Service<wam_srvs::srv::CartPositionMove>::SharedPtr cart_pos_move_srv;
  rclcpp::Service<wam_srvs::srv::CartOrientationMove>::SharedPtr cart_ortn_move_srv;
  rclcpp::Service<wam_srvs::srv::CartPoseMove>::SharedPtr pose_move_srv;
  rclcpp::Service<wam_srvs::srv::JointTrajectoryMove>::SharedPtr joint_traj_srv;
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
    auto joint_pose_move_cb =
        [this](
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<wam_srvs::srv::JointMove::Request> req,
            std::shared_ptr<wam_srvs::srv::JointMove::Response> resp) -> void {
      (void)request_header;
      jp_type jp;
      if (DOF != req->joint_state.position.size()) {
        RCLCPP_ERROR(this->get_logger(), "Invalied Command. Please enter %f Joint Positions", DOF);
        resp->response = false;
      } else {
        RCLCPP_INFO(this->get_logger(), "Moving WAM to commanded Joint Positions");
        for (int i = 0; i < (int)DOF; i++) {
          jp(i) = req->joint_state.position[i];
        }
        this->wam.moveTo(jp);
        resp->response = true;
      }
    };
    auto cart_pos_move_cb =
        [this](
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<wam_srvs::srv::CartPositionMove::Request> req,
            std::shared_ptr<wam_srvs::srv::CartPositionMove::Response> resp)
        -> void {
      (void)request_header;
      cp_type cp;
      RCLCPP_INFO(this->get_logger(),
                  "Moving WAM to commanded Cartesian Positions");
      cp << req->position.x, req->position.y, req->position.z;
      this->wam.moveTo(cp);
      resp->response = true;
    };
    auto ortn_move_cb =
        [this](
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<wam_srvs::srv::CartOrientationMove::Request>
                req,
            std::shared_ptr<wam_srvs::srv::CartOrientationMove::Response> resp)
        -> void {
      (void)request_header;
      Eigen::Quaterniond co;
      RCLCPP_INFO(this->get_logger(),
                  "Moving WAM to commanded Cartesian Orientation");
      co.x() = req->orientation.x;
      co.y() = req->orientation.y;
      co.z() = req->orientation.z;
      co.w() = req->orientation.w;
      this->wam.moveTo(co);
      resp->response = true;
    };
    auto pose_move_cb =
        [this](const std::shared_ptr<rmw_request_id_t> request_header,
               const std::shared_ptr<wam_srvs::srv::CartPoseMove::Request> req,
               std::shared_ptr<wam_srvs::srv::CartPoseMove::Response> resp)
        -> void {
      (void)request_header;
      pose_type pose;
      RCLCPP_INFO(this->get_logger(),
                  "Moving WAM to commanded Cartesian Pose");
      pose.get<0>() << req->pose.position.x, req->pose.position.y, req->pose.position.z;
      resp->response = true;
      Eigen::Quaterniond co;
      pose.get<1>().x() = req->pose.orientation.x;
      pose.get<1>().y() = req->pose.orientation.y;
      pose.get<1>().z() = req->pose.orientation.z;
      pose.get<1>().w() = req->pose.orientation.w;
      this->wam.moveTo(pose);
      resp->response = true;
    };
    auto joint_traj_cb =
        [this](const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<wam_srvs::srv::JointTrajectoryMove::Request> req,
            std::shared_ptr<wam_srvs::srv::JointTrajectoryMove::Response> resp)
        -> void {
      RCLCPP_INFO(this->get_logger(),
                  "Moving WAM to commanded Joint Trajectory");
      (void)request_header;
      for (int i = 0; i < (int)req->joint_trajectory.points.size(); i++) {
        trajectory_msgs::msg::JointTrajectoryPoint traj_point = req->joint_trajectory.points[i];
        if (traj_point.positions.size() != DOF) {
          resp->response = false;
          break;
        } else {
          jp_type jp;
          for (int j = 0; j < (int)DOF; j++) {
            jp(j) = traj_point.positions[j];
          }
          this->wam.moveTo(jp);
        }
      }
      resp->response = true;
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
            "/wam/holdCartOrientation", holdCO);
    hold_pose_srv = create_service<wam_srvs::srv::HoldCartPose>(
        "/wam/holdCartPose", holdPose);
    joint_pos_move_srv = create_service<wam_srvs::srv::JointMove>(
        "/wam/moveToJointPosition", joint_pose_move_cb);
    cart_pos_move_srv = create_service<wam_srvs::srv::CartPositionMove>(
        "/wam/moveToCartPosition", cart_pos_move_cb);
    cart_ortn_move_srv = create_service<wam_srvs::srv::CartOrientationMove>(
        "/wam/moveToCartOrientation", ortn_move_cb);
    pose_move_srv = create_service<wam_srvs::srv::CartPoseMove>(
        "/wam/moveToCartPose", pose_move_cb);
    joint_traj_srv = create_service<wam_srvs::srv::JointTrajectoryMove>(
        "/wam/moveToJointTrajectory", joint_traj_cb);
  }
};

template <size_t DOF>
class Wam_Publisher : public rclcpp::Node {
  BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);

protected:
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr jp_pub;
  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pose_pub;
  // Libbarrett
  systems::Wam<DOF> &wam;
  pose_type wam_tool_pose;
  Eigen::Quaterniond wam_tool_orientation;
  jp_type js;
  jv_type jv;
  // ROS2 messages
  geometry_msgs::msg::Pose pose;
  sensor_msgs::msg::JointState jp;
  rclcpp::TimerBase::SharedPtr timer_jp, timer_pose;
  void publish_jp();
  void publish_pose();

public:
  explicit Wam_Publisher(systems::Wam<DOF> &wam_)
      : Node("wam_publisher"), wam(wam_) {
    jp_pub = this->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states", 100);
    pose_pub = this->create_publisher<geometry_msgs::msg::Pose>("/wam/ToolPose", 100);
    jp.name.resize(DOF);
    for (int i = 0; i < (int)DOF; i++) {
      jp.name.at(i) = "q" + std::to_string(i+1);
    }
    timer_jp = this->create_wall_timer(
        2ms, std::bind(&Wam_Publisher::publish_jp, this));
    timer_pose = this->create_wall_timer(
        2ms, std::bind(&Wam_Publisher::publish_pose, this));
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
void Wam_Publisher<DOF>::publish_pose() {
  wam_tool_pose = wam.getToolPose();
  pose.position.x = wam_tool_pose.get<0>()(0);
  pose.position.y = wam_tool_pose.get<0>()(1);
  pose.position.z = wam_tool_pose.get<0>()(2);
  pose.orientation.x = wam_tool_pose.get<1>().x();
  pose.orientation.y = wam_tool_pose.get<1>().y();
  pose.orientation.z = wam_tool_pose.get<1>().z();
  pose.orientation.w = wam_tool_pose.get<1>().w();
  pose_pub->publish(pose);
}

template<size_t DOF>
int wam_main(int argc, char **argv, ProductManager &pm,
             systems::Wam<DOF> &wam) {
  BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);
  rclcpp::init(argc, argv);
  auto node_pub = std::make_shared<Wam_Publisher<DOF>>(wam);
  auto node_srv = std::make_shared<Wam_Services<DOF>>(
      wam, "/wam/moveHome", "/wam/gravityCompensate", "/wam/idle");
  //auto node_sub = std::make_shared<Wam_Subscriber<DOF>>(wam);
  while (rclcpp::ok() &&
         pm.getSafetyModule()->getMode() == SafetyModule::ACTIVE) {
    rclcpp::spin_some(node_pub);
    rclcpp::spin_some(node_srv);
  //  rclcpp::spin_some(node_sub);
  }
  pm.getSafetyModule()->waitForMode(SafetyModule::IDLE);
  rclcpp::shutdown();
  return 0;
}
