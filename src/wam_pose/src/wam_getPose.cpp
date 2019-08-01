#include <iostream>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include "sensor_msgs/JointState.h"
#include "geometry_msgs/Pose.h"
#include <eigen_conversions/eigen_msg.h>

class Wam_pose{
   public:
      ros::Publisher wam_jp_pub;
      ros::NodeHandle n;
      geometry_msgs::Pose msg;
      robot_model_loader::RobotModelLoader robot_model_loader;
      robot_model::RobotModelPtr kinematic_model; 
      robot_state::RobotStatePtr kinematic_state;
      //Wam_pose();
      void callback(const sensor_msgs::JointState::ConstPtr &jp);
};

//Wam_pose::Wam_pose() {
   // wam_jp_pub = n.advertise<std_msgs::String>("wam/ToolPose", 1000);
//}

void Wam_pose::callback(const sensor_msgs::JointState::ConstPtr &jp) {
      const double val = jp->position.at(0);
      kinematic_state->setJointPositions("J1", &val);
      const double val1 = jp->position.at(1);
      kinematic_state->setJointPositions("J2", &val1);
      const double val2 = jp->position.at(2);
      kinematic_state->setJointPositions("J3", &val2);
      const double val3 = jp->position.at(3);
      kinematic_state->setJointPositions("J4", &val3);  
      const Eigen::Affine3d &end_effector_state = kinematic_state->getGlobalLinkTransform("J4");
      tf::poseEigenToMsg(end_effector_state, msg);
     // std::cout<<"Reached Here" << std::endl;
      wam_jp_pub.publish(msg);
}

int main(int argc, char **argv)
{
   ros::init(argc, argv, "wam_pose");
   ros::NodeHandle n;
   robot_model_loader::RobotModelLoader robot_model_loader("robot_description");
   robot_model::RobotModelPtr kinematic_model = robot_model_loader.getModel();
   robot_state::RobotStatePtr kinematic_state(new robot_state::RobotState(kinematic_model)); 
    
   //kinematic_state->setJointPositions("J1", &val);                                            //set joint positions for all the joints based on /joint_state topic
  // const Eigen::Affine3d &end_effector_state = kinematic_state->getGlobalLinkTransform("J4"); //end effector state
   //std::cout << end_effector_state.translation() << std::endl;                                //outputs a 1x3 translation vector
   //std::cout << end_effector_state.rotation() << std::endl;
   Wam_pose wam_pose;
   wam_pose.robot_model_loader = robot_model_loader;
   wam_pose.kinematic_model = kinematic_model;
   wam_pose.kinematic_state = kinematic_state;
   wam_pose.n = n;
   wam_pose.wam_jp_pub = n.advertise<geometry_msgs::Pose>("wam/ToolPose", 1000);
   ros::Rate loop_rate(10);
    ros::Subscriber wam_pose_ = n.subscribe("/joint_states", 1000, &Wam_pose::callback, &wam_pose);
   ros::spin();
   return 0;
}