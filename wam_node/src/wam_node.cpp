#include <iostream>
#include <memory>
#include "rclcpp/rclcpp.hpp"
//Standard ROS messages
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
//Custom WAM srvs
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
//Custom WAM msgs
#include "wam_msgs/msg/rt_joint_positions.hpp"
#include "wam_msgs/msg/rt_joint_velocities.hpp"
#include "wam_msgs/msg/rt_cart_position.hpp"
#include "wam_msgs/msg/rt_cart_orientation.hpp"
#include "wam_msgs/msg/rt_cart_pose.hpp"
#include "wam_msgs/msg/rt_angular_velocity.hpp"
#include "wam_msgs/msg/rt_linear_velocity.hpp"
#include "wam_msgs/msg/rt_linearand_angular_velocity.hpp"
//Barrett Headers
#include <barrett/products/product_manager.h>
#include <barrett/standard_main_function.h>
#include <barrett/systems.h>
#include <barrett/units.h>
#include <barrett/systems/wam.h>
#include <barrett/detail/stl_utils.h>

#include "tf2/LinearMath/Matrix3x3.h"
//Custom Headers
#include "custom_systems.h"
#include "wam_publishers.h"
#include "wam_subscribers.h"
#include "wam_services.h"
using namespace barrett;

template <size_t DOF>
int wam_main(int argc, char **argv, ProductManager &pm,
             systems::Wam<DOF> &wam) {
  BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);
  wam.gravityCompensate(true);
  rclcpp::init(argc, argv);
  pm.getSafetyModule()->setVelocityLimit(1.5);
  pm.getSafetyModule()->setTorqueLimit(3.0);
  auto publish_node = std::make_shared<WamPublishers<DOF>>(wam);
  auto service_node = std::make_shared<WamServices<DOF>>(wam, pm);
  auto subscriber_node = std::make_shared<WamSubscribers<DOF>>(wam, pm);
  rclcpp::Rate loop_rate(kPublishFrequency);
  while (rclcpp::ok() &&
         pm.getSafetyModule()->getMode() == SafetyModule::ACTIVE) {
    rclcpp::spin_some(publish_node);
    rclcpp::spin_some(service_node);
    rclcpp::spin_some(subscriber_node);
    subscriber_node->updateRT();
    loop_rate.sleep();
  }
  pm.getSafetyModule()->waitForMode(SafetyModule::IDLE);
  rclcpp::shutdown();
  return 0;
}
