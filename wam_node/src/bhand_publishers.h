#ifndef WAM_NODE_SRC_BHAND_PUBLISHER_
#define WAM_NODE_SRC_BHAND_PUBLISHER_

class BhandPublishers : public rclcpp::Node {
  BARRETT_UNITS_FIXED_SIZE_TYPEDEFS;

 public:
  explicit BhandPublishers(Hand &hand) : Node("BhandPublishers"), hand_(hand) {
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
  }

 protected:
  // function to publish barrett hand joint states
	Hand &hand_;
	rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr bhand_joint_position_pub_;
  void publishJointPositions();
  rclcpp::TimerBase::SharedPtr bhand_joint_position_pub_timer_;
  sensor_msgs::msg::JointState bhand_joint_position_msg_;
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
#endif  // WAM_NODE_SRC_BHAND_PUBLISHER_
