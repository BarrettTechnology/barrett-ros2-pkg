#include <iostream>
#include <memory>
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
//WAM srvs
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
#include "wam_srvs/srv/velocity_limit.hpp"
//WAM msgs
#include "wam_msgs/msg/rt_joint_positions.hpp"
#include "wam_msgs/msg/rt_joint_velocities.hpp"
#include "wam_msgs/msg/rt_cart_position.hpp"
#include "wam_msgs/msg/rt_cart_orientation.hpp"
#include "wam_msgs/msg/rt_cart_pose.hpp"
#include "wam_msgs/msg/rt_angular_velocity.hpp"
#include "wam_msgs/msg/rt_linear_velocity.hpp"
#include "wam_msgs/msg/rt_linearand_angular_velocity.hpp"

#include <barrett/products/product_manager.h>
#include <barrett/standard_main_function.h>
#include <barrett/systems.h>
#include <barrett/units.h>
#include <barrett/systems/wam.h>
#include <barrett/detail/stl_utils.h>
#include "tf2/LinearMath/Matrix3x3.h"
#include <chrono>
#include "CustomSystems.h"
using namespace std::chrono_literals;
using namespace barrett;
static const int PUBLISH_FREQ = 250;
rclcpp::Time rt_msg_timeout(0,500000000);  //Timeout for RT messages: 0.3 seconds
static const double SPEED = 0.03; // Default Cartesian Velocity
const double defaultRateLimits = 1; //1m/s
//Simple Function for converting Quaternion to RPY
math::Vector<3>::type toRPY(Eigen::Quaterniond inquat)
{
  math::Vector<3>::type newRPY;
  tf2::Quaternion q(inquat.x(), inquat.y(), inquat.z(), inquat.w());
  tf2::Matrix3x3(q).getRPY(newRPY[0], newRPY[1], newRPY[2]);
  return newRPY;
}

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
  rclcpp::Service<wam_srvs::srv::VelocityLimit>::SharedPtr velocity_limit_srv;
  systems::Wam<DOF> &wam;
  ProductManager &pm;
public:
  explicit Wam_Services(systems::Wam<DOF> &wam_, ProductManager &pm_,
                        const std::string &mv_home_name,
                        const std::string &gravity_comp_name,
                        const std::string &idle_name)
      : Node("wam_node"), wam(wam_), pm(pm_) {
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
      if (req->gravity_compensate == true) {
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
        RCLCPP_ERROR(this->get_logger(), "Invalid Command. Please enter %f Joint Positions", DOF);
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
    auto velocity_limit_cb =
        [this](const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<wam_srvs::srv::VelocityLimit::Request> req,
            std::shared_ptr<wam_srvs::srv::VelocityLimit::Response> resp)
        -> void {
      (void)request_header;
      RCLCPP_INFO(this->get_logger(),
                  "Setting WAM Velocity Limit");
      this->pm.getSafetyModule()->setVelocityLimit(req->velocity_limit);
      (void)resp;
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
    velocity_limit_srv = create_service<wam_srvs::srv::VelocityLimit>("/wam/setVelocityLimit", velocity_limit_cb);
  }
};

template <size_t DOF>
class Wam_Publishers : public rclcpp::Node {
  BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);

protected:
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr jp_pub;
  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pose_pub;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr toolVelocityPub;
  // Libbarrett
  systems::Wam<DOF> &wam;
  pose_type wam_tool_pose;
  pose_type curToolPose, prevToolPose;
  rclcpp::Time curVelPublishTime, prevVelPublishTime;
  Eigen::Quaterniond wam_tool_orientation;
  jp_type js;
  jv_type jv;
  jt_type jt;
  bool firstPublish;
  geometry_msgs::msg::Twist calcToolVelocity(rclcpp::Time curVelPublishTime,
                                        rclcpp::Time prevVelPublishTime,
                                        pose_type curToolPose,
                                        pose_type prevToolPose);
  // ROS2 messages
  geometry_msgs::msg::Pose pose;
  sensor_msgs::msg::JointState jp;
  geometry_msgs::msg::Twist wamToolVelocity;
  rclcpp::TimerBase::SharedPtr timer_jp, timer_pose, toolVelocityTimer;
  void publish_jp();
  void publish_pose();
  void publishToolVelocity();

public:
  explicit Wam_Publishers(systems::Wam<DOF> &wam_)
      : Node("Wam_Publishers"), wam(wam_) {
    firstPublish = true;
    jp_pub = this->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states", 100);
    pose_pub = this->create_publisher<geometry_msgs::msg::Pose>("/wam/ToolPose", 100);
    toolVelocityPub = this->create_publisher<geometry_msgs::msg::Twist>("/wam/toolVelocity",100);
    jp.name.resize(DOF);
    for (int i = 0; i < (int)DOF; i++) {
      jp.name.at(i) = "q" + std::to_string(i+1);
    }
    timer_jp = this->create_wall_timer(
        2ms, std::bind(&Wam_Publishers::publish_jp, this));
    timer_pose = this->create_wall_timer(
        2ms, std::bind(&Wam_Publishers::publish_pose, this));
    toolVelocityTimer = this->create_wall_timer(2ms, std::bind(&Wam_Publishers::publishToolVelocity, this));
  }
};

template<size_t DOF>
void Wam_Publishers<DOF>::publish_jp() {
  js = wam.getJointPositions();
  jp.position.resize(DOF);
  jp.velocity.resize(DOF);
  jp.effort.resize(DOF);
  jv = wam.getJointVelocities();
  jt = wam.getJointTorques();
  for (int i = 0; i < (int)DOF; i++) {
    jp.position.at(i) = js(i);
    jp.velocity.at(i) = jv(i);
    jp.effort.at(i) = jt(i);
  }
  jp_pub->publish(jp);
}

template<size_t DOF>
void Wam_Publishers<DOF>::publish_pose() {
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

template <size_t DOF>
geometry_msgs::msg::Twist Wam_Publishers<DOF>::calcToolVelocity(rclcpp::Time curVelPublishTime,
                                           rclcpp::Time prevVelPublishTime,
                                           pose_type curToolPose,
                                           pose_type prevToolPose) {
  geometry_msgs::msg::Twist toolVelocity;
  toolVelocity.linear.x = (curToolPose.get<0>()(0) - prevToolPose.get<0>()(0)) / ((curVelPublishTime.nanoseconds() - prevVelPublishTime.nanoseconds()) * 1000000000);
  toolVelocity.linear.y = (curToolPose.get<0>()(1) - prevToolPose.get<0>()(1)) / ((curVelPublishTime.nanoseconds() - prevVelPublishTime.nanoseconds()) * 1000000000);
  toolVelocity.linear.z = (curToolPose.get<0>()(2) - prevToolPose.get<0>()(2)) / ((curVelPublishTime.nanoseconds() - prevVelPublishTime.nanoseconds()) * 1000000000);
  
  math::Vector<3>::type curWamRPY = toRPY(curToolPose.get<1>());
  math::Vector<3>::type prevWamRPY = toRPY(prevToolPose.get<1>());
  toolVelocity.angular.x = (curWamRPY(0) - prevWamRPY(0)) / ((curVelPublishTime.nanoseconds() - prevVelPublishTime.nanoseconds()) * 1000000000);
  toolVelocity.angular.y = (curWamRPY(1) - prevWamRPY(1)) / ((curVelPublishTime.nanoseconds() - prevVelPublishTime.nanoseconds()) * 1000000000);
  toolVelocity.angular.z = (curWamRPY(2) - prevWamRPY(2)) / ((curVelPublishTime.nanoseconds() - prevVelPublishTime.nanoseconds()) * 1000000000);
  return toolVelocity;
}

template<size_t DOF>
void Wam_Publishers<DOF>::publishToolVelocity() {
  if (firstPublish) {
    firstPublish = false;
    prevToolPose = wam.getToolPose();
    prevVelPublishTime = rclcpp::Node::now();
    wamToolVelocity.linear.x = 0;
    wamToolVelocity.linear.y = 0;
    wamToolVelocity.linear.z = 0;
    wamToolVelocity.angular.x = 0;
    wamToolVelocity.angular.y = 0;
    wamToolVelocity.angular.z = 0;
    toolVelocityPub->publish(wamToolVelocity); 
  } else {
    curVelPublishTime = rclcpp::Node::now();
    curToolPose = wam.getToolPose();
    toolVelocityPub->publish(calcToolVelocity(curVelPublishTime, prevVelPublishTime, curToolPose, prevToolPose));
    prevToolPose = curToolPose;
    prevVelPublishTime = curVelPublishTime;
  }
}

template <size_t DOF>
class Wam_Subscribers : public rclcpp::Node {
  BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);
 
 protected:
  rclcpp::Subscription<wam_msgs::msg::RTJointPositions>::SharedPtr
      rt_joint_positions_sub;
  rclcpp::Subscription<wam_msgs::msg::RTLinearandAngularVelocity>::SharedPtr
      rt_linear_angular_velocity_sub;
  rclcpp::Subscription<wam_msgs::msg::RTAngularVelocity>::SharedPtr
      rt_angular_velocity_sub;
  rclcpp::Subscription<wam_msgs::msg::RTLinearVelocity>::SharedPtr
      rt_linear_velocity_sub;
  rclcpp::Subscription<wam_msgs::msg::RTCartPosition>::SharedPtr
      rt_cart_position_sub;
  rclcpp::Subscription<wam_msgs::msg::RTCartPose>::SharedPtr rt_cart_pose_sub;
  rclcpp::Subscription<wam_msgs::msg::RTCartOrientation>::SharedPtr
      rt_cart_orientation_sub;
  rclcpp::Subscription<wam_msgs::msg::RTJointVelocities>::SharedPtr
      rt_joint_velocity_sub;
  systems::Wam<DOF> &wam;
  ProductManager& pm;
  //RT Status indicators
  bool rt_joint_position_status; 
  bool rt_linear_angular_velocity_status; 
  bool rt_linear_velocity_status;
  bool rt_angular_velocity_status;
  bool rt_pose_cmd_status; 
  bool rt_cart_position_cmd_status; 
  bool rt_cart_orientation_cmd_status; 
  bool rt_joint_velocity_status; 
  bool new_rt_cmd; //Indicator for new command
  double linear_velocity_mag, angular_velocity_mag;
  //Message Times
  rclcpp::Time rt_joint_position_msg_time; 
  rclcpp::Time rt_linear_angular_velocity_msg_time; 
  rclcpp::Time rt_linear_velocity_msg_time;
  rclcpp::Time rt_angular_velocity_msg_time;
  rclcpp::Time rt_pose_cmd_msg_time; 
  rclcpp::Time rt_cart_position_cmd_msg_time; 
  rclcpp::Time rt_cart_orientation_cmd_msg_time; 
  rclcpp::Time rt_joint_velocity_msg_time;
  //Wam Commands 
  jp_type jp_cmd, jp_rl_cmd;
  cp_type rt_linear_velocity_cmd, rt_cartesian_position_cmd, rt_cartesian_position_rl;
  jv_type rt_jv_cmd;
  math::Vector<3>::type rt_angular_velocity_cmd;
  Eigen::Quaterniond rt_cartesian_orientation_cmd, rt_cartesian_orientation_rl;
  //Libbarrett Systems
  Multiplier<double, cp_type, cp_type> mult_linear;
  Multiplier<double, math::Vector<3>::type, math::Vector<3>::type> mult_angular;
  systems::TupleGrouper<cp_type, Eigen::Quaterniond> rt_pose_cmd;
  systems::ExposedOutput<jp_type> jp_track;
  systems::RateLimiter<jp_type> jp_rl;
  systems::RateLimiter<cp_type> cp_rl;
  //systems::RateLimiter<Eigen::Quaterniond> co_rl;
  systems::Ramp ramp, ramp1;
  systems::Summer<cp_type> cart_position_sum;
  systems::Summer<math::Vector<3>::type> cart_orientation_sum;
  systems::ExposedOutput<pose_type> pose_track; //system for RT Cartesian Pose command
  systems::ExposedOutput<cp_type> cp_track, curr_cp; //system for RT Cartesian Position command
  systems::ExposedOutput<math::Vector<3>::type> co_track, curr_co; //system for RT Cartesian Orientation command
  systems::ExposedOutput<Eigen::Quaterniond> curr_co_quat, co_track_quat;
  systems::ExposedOutput<jv_type> jv_track; //system for RT Joint Velocity command
  systems::ExposedOutput<cv_type> linear_vel_track; //system for RT Linear Velocity command
  systems::ExposedOutput<math::Vector<3>::type> angular_vel_track; //system for RT Angular Velocity Command
  ToQuaternion to_quat;
  //subscription callbacks
  void rt_joint_position_cb(const wam_msgs::msg::RTJointPositions::SharedPtr msg);
  void rt_linear_angular_velocity_cb(const wam_msgs::msg::RTLinearandAngularVelocity::SharedPtr msg);
  void rt_angular_velocity_cb(const wam_msgs::msg::RTAngularVelocity::SharedPtr msg);
  void rt_linear_velocity_cb(const wam_msgs::msg::RTLinearVelocity::SharedPtr msg);
  void rt_cart_position_cb(const wam_msgs::msg::RTCartPosition::SharedPtr msg);
  void rt_cart_pose_cb(const wam_msgs::msg::RTCartPose::SharedPtr msg);
  void rt_cart_orientation_cb(const wam_msgs::msg::RTCartOrientation::SharedPtr msg);
  void rt_joint_velocity_cb(const wam_msgs::msg::RTJointVelocities::SharedPtr msg);

 public:
  void UpdateRT();
  explicit Wam_Subscribers(systems::Wam<DOF>& wam_, ProductManager& pm_)
      : Node("wam_subscribers"), wam(wam_), pm(pm_), ramp(NULL, SPEED), ramp1(NULL, SPEED) {
    linear_velocity_mag = SPEED;
    angular_velocity_mag = SPEED;
    pm.getExecutionManager()->startManaging(ramp); //starting ramp manager
    pm.getExecutionManager()->startManaging(ramp1); //starting ramp manager
  //  rt_joint_position_status = false;
    rt_linear_angular_velocity_status = false;
    rt_linear_velocity_status = false;
    rt_angular_velocity_status = false;
    rt_pose_cmd_status = false;
    rt_cart_position_cmd_status = false;
    rt_cart_orientation_cmd_status = false;
    rt_joint_velocity_status = false;
    new_rt_cmd = false;
    rt_joint_positions_sub = this->create_subscription<wam_msgs::msg::RTJointPositions>(
        "/wam/RTJointPositionCMD", 100,
        std::bind(&Wam_Subscribers::rt_joint_position_cb, this, std::placeholders::_1));
    rt_linear_angular_velocity_sub = this->create_subscription<wam_msgs::msg::RTLinearandAngularVelocity>(
        "/wam/RTLinearandAngularVelocityCMD", 100,
        std::bind(&Wam_Subscribers::rt_linear_angular_velocity_cb, this, std::placeholders::_1));
    rt_angular_velocity_sub = this->create_subscription<wam_msgs::msg::RTAngularVelocity>(
        "/wam/RTAngularVelocityCMD", 100,
        std::bind(&Wam_Subscribers::rt_angular_velocity_cb, this, std::placeholders::_1));
    rt_linear_velocity_sub = this->create_subscription<wam_msgs::msg::RTLinearVelocity>(
        "/wam/RTLinearVelocityCMD", 100,
        std::bind(&Wam_Subscribers::rt_linear_velocity_cb, this, std::placeholders::_1));
    rt_cart_position_sub = this->create_subscription<wam_msgs::msg::RTCartPosition>(
        "/wam/RTCartPositionCMD", 100,
        std::bind(&Wam_Subscribers::rt_cart_position_cb, this, std::placeholders::_1));
    rt_cart_pose_sub = this->create_subscription<wam_msgs::msg::RTCartPose>(
        "/wam/RTCartPoseCMD", 100,
        std::bind(&Wam_Subscribers::rt_cart_pose_cb, this, std::placeholders::_1));
    rt_cart_orientation_sub =
        this->create_subscription<wam_msgs::msg::RTCartOrientation>(
            "/wam/RTCartOrientationCMD", 100,
            std::bind(&Wam_Subscribers::rt_cart_orientation_cb, this,
                      std::placeholders::_1));
    rt_joint_velocity_sub =
        this->create_subscription<wam_msgs::msg::RTJointVelocities>(
            "/wam/RTJointVelocityCMD", 100,
            std::bind(&Wam_Subscribers::rt_joint_velocity_cb, this,
                      std::placeholders::_1));
  }
};
template <size_t DOF>
void Wam_Subscribers<DOF>::rt_joint_position_cb(
    const wam_msgs::msg::RTJointPositions::SharedPtr msg) {
  if (msg->joint_states.size() != DOF) {
    RCLCPP_ERROR(this->get_logger(), "Invalid Joint Position Command received. Please enter %d Joint Positions and Rate Limits", DOF);
    return;
  }
  if (rt_joint_position_status) {
    for (int i = 0; i < (int)DOF; i++) {
      jp_cmd[i] = msg->joint_states[i];
      if (msg->rate_limits.size() != DOF) {
        jp_rl_cmd[i] = defaultRateLimits;
      } else {
        jp_rl_cmd[i] = msg->rate_limits[i];
      }
    }
    new_rt_cmd = true;
  }
  rt_joint_position_msg_time =  rclcpp::Clock().now();
}

template <size_t DOF>
void Wam_Subscribers<DOF>::rt_linear_angular_velocity_cb(
    const wam_msgs::msg::RTLinearandAngularVelocity::SharedPtr msg) {
  if (rt_linear_angular_velocity_status) {
    for (int i = 0; i < 3; i++) {
      rt_linear_velocity_cmd[i] = msg->linear_velocity_direction[i];
      rt_angular_velocity_cmd[i] = msg->angular_velocity_direction[i];
    }
    new_rt_cmd = true;
    if (msg->linear_velocity_magnitude != 0) {
      linear_velocity_mag = msg->linear_velocity_magnitude;
    }
    if (msg->angular_velocity_magnitude != 0) {
      angular_velocity_mag = msg->angular_velocity_magnitude;
    }
  }
  rt_linear_angular_velocity_msg_time =  rclcpp::Clock().now();
}

template <size_t DOF>
void Wam_Subscribers<DOF>::rt_angular_velocity_cb(
    const wam_msgs::msg::RTAngularVelocity::SharedPtr msg) {
  if (rt_angular_velocity_status) {
    for (int i = 0; i < 3; i++) {
      rt_angular_velocity_cmd[i] = msg->direction[i];
    }
    new_rt_cmd = true;
    if (msg->magnitude != 0) {
      angular_velocity_mag = msg->magnitude;
    }
  }
  rt_angular_velocity_msg_time =  rclcpp::Clock().now();
}

template <size_t DOF>
void Wam_Subscribers<DOF>::rt_linear_velocity_cb(
    const wam_msgs::msg::RTLinearVelocity::SharedPtr msg) {
  if (rt_linear_velocity_status) {
    for (int i = 0; i < 3; i++) {
      rt_linear_velocity_cmd[i] = msg->direction[i];
    }
    new_rt_cmd = true;
    if (msg->magnitude != 0) {
      linear_velocity_mag = msg->magnitude;
    }
  }
  rt_linear_velocity_msg_time =  rclcpp::Clock().now();
}

template <size_t DOF>
void Wam_Subscribers<DOF>::rt_cart_position_cb(
    const wam_msgs::msg::RTCartPosition::SharedPtr msg) {
  if (rt_cart_position_cmd_status) {
    if (msg->rate_limits.size() == 3) {
      for (int i = 0; i < 3; i++) {
        rt_cartesian_position_rl[i] = msg->rate_limits[i];
      }
    } else {
      for (int i = 0; i < 3; i++) {
        rt_cartesian_position_rl[i] = defaultRateLimits;
      }
    }
    rt_cartesian_position_cmd << msg->point.x, msg->point.y, msg->point.z;
    new_rt_cmd = true;
  }
  rt_cart_position_cmd_msg_time =  rclcpp::Clock().now();
}

template <size_t DOF>
void Wam_Subscribers<DOF>::rt_cart_pose_cb(
    const wam_msgs::msg::RTCartPose::SharedPtr msg) {
  if (rt_pose_cmd_status) {
    if (msg->position_rate_limits.size() == 3) {
      for (int i = 0; i < 3; i++) {
        rt_cartesian_position_rl[i] = msg->position_rate_limits[i];
      }
    } else {
      for (int i = 0; i < 3; i++) {
        rt_cartesian_position_rl[i] = defaultRateLimits;
      }
    }
    rt_cartesian_position_cmd << msg->point.x, msg->point.y, msg->point.z;
    rt_cartesian_orientation_cmd.x() = msg->orientation.x;
    rt_cartesian_orientation_cmd.y() = msg->orientation.y;
    rt_cartesian_orientation_cmd.z() = msg->orientation.z;
    rt_cartesian_orientation_cmd.w() = msg->orientation.w;
    if (msg->orientation_rate_limits.size() == 4) {
      rt_cartesian_orientation_rl.x() = msg->orientation_rate_limits[0];
      rt_cartesian_orientation_rl.y() = msg->orientation_rate_limits[1];
      rt_cartesian_orientation_rl.z() = msg->orientation_rate_limits[2];
      rt_cartesian_orientation_rl.w() = msg->orientation_rate_limits[3];
    } else {
      rt_cartesian_orientation_rl.x() = defaultRateLimits;
      rt_cartesian_orientation_rl.y() = defaultRateLimits;
      rt_cartesian_orientation_rl.z() = defaultRateLimits;
      rt_cartesian_orientation_rl.w() = defaultRateLimits;
    }
    new_rt_cmd = true;
  }
  rt_pose_cmd_msg_time =  rclcpp::Clock().now();
}

template <size_t DOF>
void Wam_Subscribers<DOF>::rt_cart_orientation_cb(
    const wam_msgs::msg::RTCartOrientation::SharedPtr msg) {
  if (rt_cart_orientation_cmd_status) {
    rt_cartesian_orientation_rl.x() =  msg->rate_limits[0];
    rt_cartesian_orientation_rl.y() = msg->rate_limits[1];
    rt_cartesian_orientation_rl.z() = msg->rate_limits[2];
    rt_cartesian_orientation_rl.w() = msg->rate_limits[3];

    rt_cartesian_orientation_cmd.x() =  msg->orientation.x;
    rt_cartesian_orientation_cmd.y() = msg->orientation.y;
    rt_cartesian_orientation_cmd.z() = msg->orientation.z;
    rt_cartesian_orientation_cmd.w() = msg->orientation.w;
    new_rt_cmd = true;
  }
  rt_cart_orientation_cmd_msg_time =  rclcpp::Clock().now();
}

template <size_t DOF>
void Wam_Subscribers<DOF>::rt_joint_velocity_cb(
    const wam_msgs::msg::RTJointVelocities::SharedPtr msg) {
  if (msg->velocities.size() != DOF) {
    RCLCPP_ERROR(this->get_logger(), "Invalid Joint Velocity command. Please enter %d velocities", DOF);
    return;
  }
  if (rt_joint_velocity_status) {
    new_rt_cmd = true;
    for (int i = 0; i < (int)DOF; i++) {
      rt_jv_cmd[i] = msg->velocities[i];
    }
    new_rt_cmd = true;
  }
  rt_joint_velocity_msg_time =  rclcpp::Clock().now();
}

template <size_t DOF>
void Wam_Subscribers<DOF>::UpdateRT() {
  if (rclcpp::Time(rt_joint_position_msg_time.nanoseconds() + rt_msg_timeout.nanoseconds())  > rclcpp::Clock().now()) {
    if (!rt_joint_position_status) {
      jp_track.setValue(wam.getJointPositions());
      jp_rl.setLimit(jp_rl_cmd);
      systems::forceConnect(jp_track.output, jp_rl.input);
      wam.trackReferenceSignal(jp_rl.output);
    } else if (new_rt_cmd) {
      jp_track.setValue(jp_cmd);
      jp_rl.setLimit(jp_rl_cmd);
    }
    rt_joint_position_status = true;
    new_rt_cmd = false;
  } else if (rclcpp::Time(rt_linear_angular_velocity_msg_time.nanoseconds() + rt_msg_timeout.nanoseconds())  > rclcpp::Clock().now()) {
    if (!rt_linear_angular_velocity_status) {
      cp_track.setValue(cp_type(0, 0, 0));
      co_track.setValue(math::Vector<3>::type(0, 0, 0));
      curr_cp.setValue(wam.getToolPosition());
      curr_co.setValue(toRPY(wam.getToolOrientation()));
      systems::forceConnect(ramp.output, mult_linear.input1);
      systems::forceConnect(ramp1.output, mult_angular.input1);
      systems::forceConnect(cp_track.output, mult_linear.input2);
      systems::forceConnect(co_track.output, mult_angular.input2);
      systems::forceConnect(mult_linear.output, cart_position_sum.getInput(0));
      systems::forceConnect(curr_cp.output, cart_position_sum.getInput(1));
      systems::forceConnect(mult_angular.output, cart_orientation_sum.getInput(0));
      systems::forceConnect(curr_co.output, cart_orientation_sum.getInput(1));
      systems::forceConnect(cart_position_sum.output, rt_pose_cmd.getInput<0>());
      systems::forceConnect(cart_orientation_sum.output, to_quat.input);
      systems::forceConnect(to_quat.output, rt_pose_cmd.getInput<1>());
      ramp.setSlope(linear_velocity_mag);
      ramp1.setSlope(angular_velocity_mag);
      ramp.stop();
      ramp1.stop();
      ramp.setOutput(0.0);
      ramp1.setOutput(0.0);
      ramp.start();
      ramp1.start();
      wam.trackReferenceSignal(rt_pose_cmd.output);
    } else if(new_rt_cmd) {
      ramp.reset();
      ramp1.reset();
      ramp.setSlope(linear_velocity_mag);
      ramp1.setSlope(angular_velocity_mag);
      cp_track.setValue(rt_linear_velocity_cmd);
      co_track.setValue(rt_angular_velocity_cmd);
      curr_cp.setValue(wam.tpoTpController.referenceInput.getValue());
      curr_co.setValue(toRPY(wam.tpoToController.referenceInput.getValue()));
    }
    rt_linear_angular_velocity_status = true;
    new_rt_cmd = false;
  } else if (rclcpp::Time(rt_angular_velocity_msg_time.nanoseconds() + rt_msg_timeout.nanoseconds())  > rclcpp::Clock().now()) {
    if (rt_angular_velocity_status) {
      co_track.setValue(math::Vector<3>::type(0, 0, 0));
      curr_co.setValue(toRPY(wam.getToolOrientation()));
      curr_cp.setValue(wam.getToolPosition());
      systems::forceConnect(ramp.output, mult_angular.input1);
      systems::forceConnect(co_track.output, mult_angular.input2);
      systems::forceConnect(mult_angular.output, cart_orientation_sum.getInput(0));
      systems::forceConnect(curr_co.output, cart_orientation_sum.getInput(1));
      systems::forceConnect(cart_orientation_sum.output, to_quat.input);
      systems::forceConnect(curr_cp.output, rt_pose_cmd.getInput<0>());
      systems::forceConnect(to_quat.output, rt_pose_cmd.getInput<1>());
      ramp.setSlope(angular_velocity_mag);
      ramp.stop();
      ramp.setOutput(0.0);
      ramp.start();
      wam.trackReferenceSignal(rt_pose_cmd.output);
    } else if(new_rt_cmd) {
      ramp.reset();
      ramp.setSlope(angular_velocity_mag);
      co_track.setValue(rt_angular_velocity_cmd);
      curr_co.setValue(toRPY(wam.tpoToController.referenceInput.getValue()));
    }
    rt_angular_velocity_status = true;
    new_rt_cmd = false;
  } else if (rclcpp::Time(rt_linear_velocity_msg_time.nanoseconds() + rt_msg_timeout.nanoseconds())  > rclcpp::Clock().now()) {
    if (rt_linear_velocity_status) {
      cp_track.setValue(cp_type(0, 0, 0));
      curr_cp.setValue(wam.getToolPosition());
      curr_co_quat.setValue(wam.getToolOrientation());
      systems::forceConnect(ramp.output, mult_linear.input1);
      systems::forceConnect(cp_track.output, mult_linear.input2);
      systems::forceConnect(mult_linear.output, cart_position_sum.getInput(0));
      systems::forceConnect(curr_cp.output, cart_position_sum.getInput(1));
      systems::forceConnect(cart_position_sum.output, rt_pose_cmd.getInput<0>());;
      systems::forceConnect(curr_co_quat.output, rt_pose_cmd.getInput<1>());
      ramp.setSlope(linear_velocity_mag);
      ramp.stop();
      ramp.setOutput(0.0);
      ramp.start();
      wam.trackReferenceSignal(rt_pose_cmd.output);
    } else if(new_rt_cmd) {
      ramp.reset();
      ramp.setSlope(linear_velocity_mag);
      cp_track.setValue(rt_linear_velocity_cmd);
      curr_cp.setValue(wam.tpoTpController.referenceInput.getValue());
    }
    rt_linear_velocity_status = true;
    new_rt_cmd = false;
  } else if (rclcpp::Time(rt_cart_position_cmd_msg_time.nanoseconds() + rt_msg_timeout.nanoseconds())  > rclcpp::Clock().now()) {
    if (rt_cart_position_cmd_status) {
      cp_track.setValue(wam.getToolPosition());
      curr_co_quat.setValue(wam.getToolOrientation());
      systems::forceConnect(cp_track.output, cp_rl.input);
      systems::forceConnect(cp_rl.output, rt_pose_cmd.getInput<0>());
      systems::forceConnect(curr_co_quat.output, rt_pose_cmd.getInput<1>());
      wam.trackReferenceSignal(rt_pose_cmd.output);
    } else if(new_rt_cmd) {
      cp_track.setValue(rt_cartesian_position_cmd);
      cp_rl.setLimit(rt_cartesian_position_rl);
    }
    rt_cart_position_cmd_status = true;
    new_rt_cmd = false;
  } else if (rclcpp::Time(rt_pose_cmd_msg_time.nanoseconds() + rt_msg_timeout.nanoseconds())  > rclcpp::Clock().now()) {
    if (rt_pose_cmd_status) {
      cp_track.setValue(wam.getToolPosition());
      co_track_quat.setValue(wam.getToolOrientation());
      systems::forceConnect(cp_track.output, cp_rl.input);
      systems::forceConnect(cp_rl.output, rt_pose_cmd.getInput<0>());
      systems::forceConnect(co_track_quat.output, rt_pose_cmd.getInput<1>()); //no connection to RL 
      wam.trackReferenceSignal(rt_pose_cmd.output);
    } else if(new_rt_cmd) {
      cp_track.setValue(rt_cartesian_position_cmd);
      co_track_quat.setValue(rt_cartesian_orientation_cmd);
    }
    rt_pose_cmd_status = true;
    new_rt_cmd = false;
  } else if (rclcpp::Time(rt_cart_orientation_cmd_msg_time.nanoseconds() + rt_msg_timeout.nanoseconds())  > rclcpp::Clock().now()) {
    if (rt_cart_orientation_cmd_status) {
      co_track_quat.setValue(wam.getToolOrientation());
      curr_cp.setValue(wam.getToolPosition());
      systems::forceConnect(curr_cp.output, rt_pose_cmd.getInput<0>());
      systems::forceConnect(co_track_quat.output, rt_pose_cmd.getInput<1>()); //no connection to RL
      wam.trackReferenceSignal(rt_pose_cmd.output);
    } else if(new_rt_cmd) {
      co_track_quat.setValue(rt_cartesian_orientation_cmd);
    }
    rt_cart_orientation_cmd_status = true;
    new_rt_cmd = false;
  } else if (rclcpp::Time(rt_joint_velocity_msg_time.nanoseconds() + rt_msg_timeout.nanoseconds())  > rclcpp::Clock().now()) {
    if (rt_joint_velocity_status) {
      jv_track.setValue(jv_type(0));
      wam.trackReferenceSignal(jv_track.output);
    } else if(new_rt_cmd) {
      jv_track.setValue(rt_jv_cmd);
    }
    rt_joint_velocity_status = true;
    new_rt_cmd = false;
  } else if (rt_joint_position_status | rt_linear_angular_velocity_status |
             rt_linear_velocity_status | rt_angular_velocity_status |
             rt_pose_cmd_status | rt_cart_position_cmd_status |
             rt_cart_orientation_cmd_status | rt_joint_velocity_status) {
    rt_joint_position_status = rt_linear_angular_velocity_status = rt_linear_velocity_status = 
    rt_angular_velocity_status = rt_pose_cmd_status = rt_cart_position_cmd_status = 
    rt_cart_orientation_cmd_status = rt_joint_velocity_status = false;
    wam.moveTo(wam.getJointPositions()); //holds if out of timeout
    RCLCPP_ERROR(this->get_logger(),"RT Control timed-out");
  }
}
template <size_t DOF>
int wam_main(int argc, char **argv, ProductManager &pm,
             systems::Wam<DOF> &wam) {
  BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);
  wam.gravityCompensate(true);
  rclcpp::init(argc, argv);
  pm.getSafetyModule()->setVelocityLimit(1.5);
	pm.getSafetyModule()->setTorqueLimit(3.0);
  auto node_pub = std::make_shared<Wam_Publishers<DOF>>(wam);
  auto node_srv = std::make_shared<Wam_Services<DOF>>(
      wam, pm, "/wam/moveHome", "/wam/gravityCompensate", "/wam/idle");
  auto node_sub = std::make_shared<Wam_Subscribers<DOF>>(wam, pm);
  rclcpp::Rate pub_rate(PUBLISH_FREQ);
  while (rclcpp::ok() &&
         pm.getSafetyModule()->getMode() == SafetyModule::ACTIVE) {
    rclcpp::spin_some(node_pub);
    rclcpp::spin_some(node_srv);
    rclcpp::spin_some(node_sub);
    node_sub->UpdateRT();
    pub_rate.sleep();
  }
  pm.getSafetyModule()->waitForMode(SafetyModule::IDLE);
  rclcpp::shutdown();
  return 0;
  }
