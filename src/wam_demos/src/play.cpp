#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <iostream>
#include <thread>
#include "std_msgs/Bool.h"
#include "sensor_msgs/JointState.h"
#include "std_msgs/Header.h"
#include "wam_msgs/RTJointPositions.h"
#include "wam_msgs/RTLinearandAngularVelocity.h"
#include "wam_msgs/RTCartPose.h"
#include "wam_msgs/RTJointVelocities.h"
#include "wam_srvs/Idle.h"
#include "wam_srvs/JointMove.h"
bool trajStatus;
void playJointPositions(std::string bag_name, ros::Publisher rt_jp_pub,
          ros::ServiceClient move_to_jp_srv_client) {
  rosbag::Bag wam_bag;
  wam_bag.open(bag_name);
  ros::Time currTime = ros::Time::now();
  ros::Time prevTime = currTime;
  ros::Time currMsgTime;
  ros::Time prevMsgTime;
  bool firstCheck = true;
  for (rosbag::MessageInstance const m : rosbag::View(wam_bag)) {
    ros::Time currTime = ros::Time::now();
    currMsgTime = m.getTime();
    if (firstCheck) {
      wam_srvs::JointMove wam_jp_srv;
      sensor_msgs::JointState::ConstPtr wamStartJP = m.instantiate<sensor_msgs::JointState>();
      wam_jp_srv.request.joint_state.position = wamStartJP->position;
      if (!move_to_jp_srv_client.call(wam_jp_srv)) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      } else if (!wam_jp_srv.response.response) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      }
      while (!trajStatus) {
        //wait for trajectory to start
      }

      while (trajStatus) {
        //wait for trajectory to end
      }
      firstCheck = false;
      prevMsgTime = currMsgTime;
    }
    wam_msgs::RTJointPositions::ConstPtr i =
        m.instantiate<wam_msgs::RTJointPositions>();
    if (i != nullptr) {
      while ((currTime - prevTime).toSec() <
             (currMsgTime - prevMsgTime).toSec()) {
        currTime = ros::Time::now();
      }
      prevMsgTime = currMsgTime;
      prevTime = currTime;
      rt_jp_pub.publish(i);
    }
  }
  wam_bag.close();
}

void playJointVelocities(std::string bag_name, ros::Publisher rt_jv_pub,
          ros::ServiceClient move_to_jp_srv_client) {
  rosbag::Bag wam_bag;
  wam_bag.open(bag_name);
  ros::Time currTime = ros::Time::now();
  ros::Time prevTime = currTime;
  ros::Time currMsgTime;
  ros::Time prevMsgTime;
  bool firstCheck = true;
  for (rosbag::MessageInstance const m : rosbag::View(wam_bag)) {
    ros::Time currTime = ros::Time::now();
    currMsgTime = m.getTime();
    if (firstCheck) {
      wam_srvs::JointMove wam_jp_srv;
      sensor_msgs::JointState::ConstPtr wamStartJP = m.instantiate<sensor_msgs::JointState>();
      wam_jp_srv.request.joint_state.position = wamStartJP->position;
      if (!move_to_jp_srv_client.call(wam_jp_srv)) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      } else if (!wam_jp_srv.response.response) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      }
      while (!trajStatus) {
        //wait for trajectory to start
      }

      while (trajStatus) {
        //wait for trajectory to end
      }
      firstCheck = false;
      prevMsgTime = currMsgTime;
    }
    wam_msgs::RTJointVelocities::ConstPtr i =
        m.instantiate<wam_msgs::RTJointVelocities>();
    if (i != nullptr) {
      while ((currTime - prevTime).toSec() <
             (currMsgTime - prevMsgTime).toSec()) {
        currTime = ros::Time::now();
      }
      prevMsgTime = currMsgTime;
      prevTime = currTime;
      rt_jv_pub.publish(*i);
    }
  }
  wam_bag.close();
}

void playToolPoses(std::string bag_name, ros::Publisher rt_tp_pub,
          ros::ServiceClient move_to_jp_srv_client) {
  rosbag::Bag wam_bag;
  wam_bag.open(bag_name);
  ros::Time currTime = ros::Time::now();
  ros::Time prevTime = currTime;
  ros::Time currMsgTime;
  ros::Time prevMsgTime;
  bool firstCheck = true;
  for (rosbag::MessageInstance const m : rosbag::View(wam_bag)) {
    wam_msgs::RTCartPose::ConstPtr i =
        m.instantiate<wam_msgs::RTCartPose>();
    ros::Time currTime = ros::Time::now();
    currMsgTime = m.getTime();
    if (firstCheck) {
      wam_srvs::JointMove wam_jp_srv;
      sensor_msgs::JointState::ConstPtr wamStartJP = m.instantiate<sensor_msgs::JointState>();
      wam_jp_srv.request.joint_state.position = wamStartJP->position;
      if (!move_to_jp_srv_client.call(wam_jp_srv)) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      } else if (!wam_jp_srv.response.response) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      }
      while (!trajStatus) {
        //wait for trajectory to start
      }

      while (trajStatus) {
        //wait for trajectory to end
      }
      firstCheck = false;
      prevMsgTime = currMsgTime;
    }
    if (i != nullptr) {
      while ((currTime - prevTime).toSec() <
             (currMsgTime - prevMsgTime).toSec()) {
        currTime = ros::Time::now();
      }
      prevMsgTime = currMsgTime;
      prevTime = currTime;
      rt_tp_pub.publish(i);
    }
  }
  wam_bag.close();
}
void playToolVelocities(std::string bag_name, ros::Publisher rt_tv_pub,
          ros::ServiceClient move_to_jp_srv_client) {
  rosbag::Bag wam_bag;
  wam_bag.open(bag_name);
  ros::Time currTime = ros::Time::now();
  ros::Time prevTime = currTime;
  ros::Time currMsgTime;
  ros::Time prevMsgTime;
  bool firstCheck = true;
  for (rosbag::MessageInstance const m : rosbag::View(wam_bag)) {
    wam_msgs::RTLinearandAngularVelocity::ConstPtr i =
        m.instantiate<wam_msgs::RTLinearandAngularVelocity>();
    ros::Time currTime = ros::Time::now();
    currMsgTime = m.getTime();
    if (firstCheck) {
      wam_srvs::JointMove wam_jp_srv;
      sensor_msgs::JointState::ConstPtr wamStartJP = m.instantiate<sensor_msgs::JointState>();
      wam_jp_srv.request.joint_state.position = wamStartJP->position;
      if (!move_to_jp_srv_client.call(wam_jp_srv)) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      } else if (!wam_jp_srv.response.response) {
        ROS_ERROR("Could not move to start Pose");
        exit(0);
      }
      while (!trajStatus) {
        //wait for trajectory to start
      }

      while (trajStatus) {
        //wait for trajectory to end
      }
      firstCheck = false;
      prevMsgTime = currMsgTime;
    } else if (i != nullptr) {
      while ((currTime - prevTime).toSec() <
             (currMsgTime - prevMsgTime).toSec()) {
        currTime = ros::Time::now();
      }
      prevMsgTime = currMsgTime; 
      prevTime = currTime;
      rt_tv_pub.publish(*i);
    }
  }
  wam_bag.close();
}
int getBagInfo(std::string rosBagName) {
  rosbag::Bag wamBag;
  wamBag.open(rosBagName);
  rosbag::View wamView(wamBag);
  std::vector<const rosbag::ConnectionInfo *> connection_info = wamView.getConnections();
  std::string topic = connection_info.at(1)->topic;
  int option;
  if (topic.compare("/wam/RTJointPositionCMD") == 0) {
    ROS_INFO("Rosbag recorded using Joint Positions");
    option = 0;
  } else if (topic.compare("/wam/RTJointVelocityCMD") == 0) {
    ROS_INFO("Rosbag recorded using Joint Velocities");
    option = 3;
  } else if (topic.compare("/wam/RTCartPoseCMD") == 0) {
    ROS_INFO("Rosbag recorded using Cartesian Poses");
    option = 1;
  } else if (topic.compare("/wam/RTLinearandAngularVelocityCMD") == 0) {
    ROS_INFO("Rosbag recorded using Linear and Angular Velocities");
    option = 2;
  }
  wamBag.close();
  return option;
}
void trajStatusCB(const std_msgs::Bool::ConstPtr& msg) {
  trajStatus = msg->data;
}

void monitorTrajStatus() {
  ros::NodeHandle n_;
  ros::Subscriber trajStatusSubscriber = n_.subscribe("/wam/trajectoryStatus", 100, trajStatusCB);
  ros::Rate loop_rate(250);
  while (ros::ok()) {
    ros::spinOnce();
    loop_rate.sleep();
  }
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "wam_play");
  ros::NodeHandle n;
  trajStatus = true;
  std::string input;
  ros::Rate loop_rate(250);
  std::string rosBagName = "wam.bag";
  if (argc > 1) {
    rosBagName = argv[1];
  }
  rosBagName = "wam_rosbags/" + rosBagName;
  std::cout << "Name:" << rosBagName << std::endl;
  std::thread trajStatusThread(monitorTrajStatus);
  trajStatusThread.detach();
  int option = getBagInfo(rosBagName); //jp:0, tp: 1, tv: 2, jv: 3
  ROS_INFO("Press any key to start Playing");
  getline(std::cin, input);
  ROS_INFO("Press ctrl-c to stop Playing");
  switch (option) {
    case 0:
      playJointPositions(
          rosBagName,
          n.advertise<wam_msgs::RTJointPositions>("/wam/RTJointPositionCMD", 100),
          n.serviceClient<wam_srvs::JointMove>("/wam/moveToJointPosition"));
          break;
    case 1:
      playToolPoses(
          rosBagName,
          n.advertise<wam_msgs::RTCartPose>("/wam/RTCartPoseCMD", 100),
          n.serviceClient<wam_srvs::JointMove>("/wam/moveToJointPosition"));
          break;
    case 2:
      playToolVelocities(
          rosBagName,
          n.advertise<wam_msgs::RTLinearandAngularVelocity>(
              "/wam/RTLinearandAngularVelocityCMD", 100),
          n.serviceClient<wam_srvs::JointMove>("/wam/moveToJointPosition"));
          break;
    case 3:
      playJointVelocities(
          rosBagName,
          n.advertise<wam_msgs::RTJointVelocities>("/wam/RTJointVelocityCMD", 100),
          n.serviceClient<wam_srvs::JointMove>("/wam/moveToJointPosition"));
          break;
  }
  while (ros::ok()) {
    ros::spinOnce();
    loop_rate.sleep();
  }
}