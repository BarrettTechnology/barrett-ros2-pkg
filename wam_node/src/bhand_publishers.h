#ifndef WAM_NODE_SRC_BHAND_PUBLISHER_
#define WAM_NODE_SRC_BHAND_PUBLISHER_

class BhandPublishers : public rclcpp::Node {
  BARRETT_UNITS_FIXED_SIZE_TYPEDEFS;

 public:
  explicit BhandPublishers(ProductManager &pm, Hand &hand, bool found_fts) : Node("BhandPublishers"), hand_(hand) {
    found_fts_ = found_fts;
    if (found_fts_) {
      fts_ = pm.getForceTorqueSensor();
    }
    bhand_joint_position_pub_ =
        this->create_publisher<sensor_msgs::msg::JointState>("/joint_states",
                                                             100);
		//kBhandJointNames defined in wam_publishers.h
    bhand_joint_position_msg_.position.resize(kBhandJointNames.size());
    bhand_joint_position_msg_.name = kBhandJointNames;
    /*Create a timer for publisher. Automatically triggers the callback
     * function every 2ms*/
    bhand_joint_position_pub_timer_ = this->create_wall_timer(
        2ms, std::bind(&BhandPublishers::publishJointPositions, this));
    fts_pub_timer_ = this->create_wall_timer(
        2ms, std::bind(&BhandPublishers::publishSensors, this));
  }

 protected:
  bool found_fts_;
  ForceTorqueSensor* fts_;
  cf_type cf_;
  ct_type ct_;
  // function to publish barrett hand joint states
	Hand &hand_;
	rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr bhand_joint_position_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Wrench>::SharedPtr fts_pub_;
  void publishJointPositions();
  void publishSensors();
  rclcpp::TimerBase::SharedPtr bhand_joint_position_pub_timer_;
  rclcpp::TimerBase::SharedPtr fts_pub_timer_;
  sensor_msgs::msg::JointState bhand_joint_position_msg_;
  geometry_msgs::msg::Wrench fts_state_;
};

void BhandPublishers::publishJointPositions() {
  hand_.update();
	Hand::jp_type hi = hand_.getInnerLinkPosition(); // get finger positions information
  Hand::jp_type ho = hand_.getOuterLinkPosition();
	for (int i = 0; i < 3; i++) {
		bhand_joint_position_msg_.position[i+2] = hi[i];
	}
	for (int j = 0; j < 3; j++) {
		bhand_joint_position_msg_.position[j+5] = ho[j];
	}
  bhand_joint_position_msg_.position[0] = -hi[3];
  bhand_joint_position_msg_.position[1] = hi[3];
  bhand_joint_position_pub_->publish(bhand_joint_position_msg_);

}

void BhandPublishers::publishSensors() {
  if (found_fts_) {
    fts_->update();
    cf_ = math::saturate(fts_->getForce(), 99.99);
    ct_ = math::saturate(fts_->getTorque(), 9.999);
    fts_state_.force.x = cf_[0];
    fts_state_.force.y = cf_[1];
    fts_state_.force.z = cf_[2];
    fts_state_.torque.x = ct_[0];
    fts_state_.torque.y = ct_[1];
    fts_state_.torque.z = ct_[2];
    fts_pub_->publish(fts_state_);
  }
}

#endif  // WAM_NODE_SRC_BHAND_PUBLISHER_
