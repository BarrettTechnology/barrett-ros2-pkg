#ifndef SRC_WAM_MOVEIT_NODE_SRC_GAZEBO_PUBLISHER_H_
#define SRC_WAM_MOVEIT_NODE_SRC_GAZEBO_PUBLISHER_H_
// Class to Publish Gazebo messages to ROS Topics
#include "bhand_interface/TactileStates.h"
class Gazebo_Publishers {
  public:
		void tactileSensorCb(ConstTactilePtr &msg);
		Gazebo_Publishers(ros::Publisher tactile_state_publisher);
		void publishMsgs();
	private:
		ros::Publisher tactile_state_publisher_;
		bhand_interface::TactileStates tactile_msg_, prev_tactile_msg_;
};

Gazebo_Publishers::Gazebo_Publishers(ros::Publisher tactile_state_publisher) : tactile_state_publisher_(tactile_state_publisher) {}

void Gazebo_Publishers::tactileSensorCb(ConstTactilePtr &msg) {
	const google::protobuf::RepeatedPtrField<std::string> collision_names = msg->collision_name();
	std::fill(tactile_msg_.tactile_states.begin(), tactile_msg_.tactile_states.end(), 0); //set all pressures to 0
	auto pressure_it = msg->pressure().begin();
	for (auto it = collision_names.begin(); it < collision_names.end(); it++) {
		std::string collision_name = *it;
		collision_name.erase(0,26); //remove "robot::base::pressure_pad_" from the message
		int collision_index = std::stoi(collision_name); //convert string to int
		tactile_msg_.tactile_states[collision_index-1] = *pressure_it;
		pressure_it++;
	}
}

void Gazebo_Publishers::publishMsgs() {
	if (prev_tactile_msg_.tactile_states == tactile_msg_.tactile_states) { //no new Gazebo message recieved. Current Pressures are 0
		std::fill(tactile_msg_.tactile_states.begin(), tactile_msg_.tactile_states.end(), 0); //set all pressures to 0
	}
	tactile_msg_.header.stamp = ros::Time::now();
	tactile_state_publisher_.publish(tactile_msg_);
	prev_tactile_msg_ = tactile_msg_;
}

#endif //SRC_WAM_MOVEIT_NODE_SRC_GAZEBO_PUBLISHER_H_