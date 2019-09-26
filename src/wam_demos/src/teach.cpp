#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <iostream>
#include <thread>
#include <sys/stat.h>
#include <math.h>
#include "sensor_msgs/JointState.h"
#include "std_msgs/Header.h"
#include "wam_msgs/RTJointPositions.h"
#include "wam_srvs/JointMove.h"
#include "wam_srvs/Idle.h"
#include "geometry_msgs/PoseStamped.h"
#include "geometry_msgs/Twist.h"
#include "wam_msgs/RTLinearandAngularVelocity.h"
#include "wam_msgs/RTCartPose.h"
#include "wam_msgs/RTJointVelocities.h"
const double rate_limits = 0.25;

class Teach {
 private:
  rosbag::Bag wam_bag;
  wam_msgs::RTJointPositions wam_jp;
  sensor_msgs::JointState curJP;
  wam_msgs::RTJointVelocities wam_jv;
  wam_msgs::RTCartPose wam_tp;
  wam_msgs::RTLinearandAngularVelocity wam_tv;
  bool jp_bag_open, tp_bag_open, tv_bag_open, jv_bag_open;
  std::string bag_name;
  bool teaching;
  bool firstWrite; //True if first message being written. First message contains start position
  ros::ServiceClient idle_srv;
  int option;
 public:
  void wam_joint_position_cb(const sensor_msgs::JointState::ConstPtr& msg);
  void wam_joint_velocity_cb(const sensor_msgs::JointState::ConstPtr& msg);
  void wam_tool_pose_cb(const geometry_msgs::PoseStamped::ConstPtr& msg); 
  void wam_tool_velocity_cb(const geometry_msgs::Twist::ConstPtr& msg);
  void start_teaching();
  void stop_teaching();
  Teach(std::string bag_name_,
                 ros::ServiceClient idle_srv_, int option_) {
    bag_name = bag_name_;
    option = option_;
    jp_bag_open = tp_bag_open = tv_bag_open = jv_bag_open = false;
    teaching = false;
    idle_srv = idle_srv_;
  }
};

void Teach::wam_joint_position_cb(
    const sensor_msgs::JointState::ConstPtr& msg) {
  curJP = *msg;
  if (jp_bag_open) {
    wam_jp.joint_states.resize(msg->position.size());
    wam_jp.rate_limits.resize(msg->position.size());
    for (int i = 0; i < msg->position.size(); i++) {
      wam_jp.joint_states.at(i) = msg->position.at(i);
      wam_jp.rate_limits.at(i) = rate_limits;
    }
    wam_bag.write("/wam/RTJointPositionCMD", ros::Time::now(), wam_jp);
  }
}

void Teach::wam_joint_velocity_cb(
    const sensor_msgs::JointState::ConstPtr& msg) {
  if (jv_bag_open) {
    wam_jv.velocities.resize(msg->velocity.size());
    for (int i = 0; i < msg->velocity.size(); i++) {
      wam_jv.velocities.at(i) = msg->velocity.at(i);
    }
    wam_bag.write("/wam/RTJointVelocityCMD", ros::Time::now(), wam_jv);
  }
}

void Teach::wam_tool_pose_cb(
    const geometry_msgs::PoseStamped::ConstPtr& msg) {
  if (tp_bag_open) {
    wam_tp.point = msg->pose.position;
    wam_tp.orientation = msg->pose.orientation;
    wam_bag.write("/wam/RTCartPoseCMD", ros::Time::now(), wam_tp);
  }
}

void Teach::wam_tool_velocity_cb(const geometry_msgs::Twist::ConstPtr& msg) {
  if (tv_bag_open) {
    wam_tv.linear_velocity_magnitude =
        sqrt((msg->linear.x * msg->linear.x) + (msg->linear.y * msg->linear.y) +
             (msg->linear.z * msg->linear.z));
    wam_tv.angular_velocity_magnitude = sqrt((msg->angular.x * msg->angular.x) +
                                             (msg->angular.y * msg->angular.y) +
                                             (msg->angular.z * msg->angular.z));
    if (wam_tv.angular_velocity_magnitude != 0) {
      wam_tv.angular_velocity_direction[0] =
          (msg->angular.x) / wam_tv.angular_velocity_magnitude;
      wam_tv.angular_velocity_direction[1] =
          (msg->angular.x) / wam_tv.angular_velocity_magnitude;
      wam_tv.angular_velocity_direction[2] =
          (msg->angular.x) / wam_tv.angular_velocity_magnitude;
    } else {
      wam_tv.angular_velocity_direction[0] = 0;
      wam_tv.angular_velocity_direction[1] = 0;
      wam_tv.angular_velocity_direction[2] = 0;
    }
    if (wam_tv.linear_velocity_magnitude != 0) {
      wam_tv.linear_velocity_direction[0] =
          (msg->linear.x) / wam_tv.linear_velocity_magnitude;
      wam_tv.linear_velocity_direction[1] =
          (msg->linear.y) / wam_tv.linear_velocity_magnitude;
      wam_tv.linear_velocity_direction[2] =
          (msg->linear.z) / wam_tv.linear_velocity_magnitude;
    } else {
      wam_tv.linear_velocity_direction[0] = 0;
      wam_tv.linear_velocity_direction[1] = 0;
      wam_tv.linear_velocity_direction[2] = 0;
    }
    wam_bag.write("/wam/RTLinearandAngularVelocityCMD", ros::Time::now(),
                  wam_tv);
  }
}

void Teach::start_teaching() {
  wam_bag.open(bag_name, rosbag::bagmode::Write);
  teaching = true;
  wam_bag.write("startJP", ros::Time::now(), curJP);
  switch (option) {
    case 0:
      jp_bag_open = true;
      break;
    case 1:
      tp_bag_open = true;
      break;
    case 2:
      tv_bag_open = true;
      break;
    case 3:
      jv_bag_open = true;
      break;
  }
  wam_srvs::Idle idle_srv_call;
  idle_srv_call.request.idle = true;
  if (!idle_srv.call(idle_srv_call)) {
    ROS_ERROR("Could not idle WAM");
    exit(0);
  } else if (!idle_srv_call.response.response) {
    ROS_ERROR("Could not idle WAM");
    exit(0);
  }
  ros::Rate loop_rate(250);
  while (ros::ok() && teaching) {
    ros::spinOnce();
    loop_rate.sleep();
  }
}

void Teach::stop_teaching() {
  jp_bag_open = tp_bag_open = tv_bag_open = jv_bag_open = false;
  wam_bag.close();
  teaching = false;
}

void parseArgs(int argc, char** argv, int& option, std::string& rosBagName) {
  if (argc == 3) {
    char* flag(argv[1]);
    if (strcmp(flag, "-n") == 0) {
      rosBagName = argv[2];
      ROS_INFO("Rosbag name: %s", rosBagName.c_str());
    } else if (strcmp(flag, "-t") == 0) {
      char* recordMode(argv[2]);
      if (strcmp(recordMode, "jp") == 0) {
        option = 0;
        ROS_INFO("Recording using joint positions");
      } else if (strcmp(recordMode, "tp") == 0) {
        option = 1;
        ROS_INFO("Recording using tool poses");
      } else if (strcmp(recordMode, "tv") == 0) {
        option = 2;
        ROS_INFO("Recording using tool velocities");
      } else if (strcmp(recordMode, "jv") == 0) {
        option = 3;
        ROS_INFO("Recording using joint velocities");
      } else {
        ROS_ERROR(
            "Incorrect recording data type specified: must be jp, tp, tv or "
            "jv.");
        exit(0);
      }
    } else {
      ROS_ERROR("Invalid flag. Usage: %s -n <bag-name> -t <record-type>",
                argv[0]);
      exit(0);
    }
  } else if (argc == 5) {
    char* flag1(argv[1]);
    if (strcmp(flag1, "-n") == 0) {
      rosBagName = argv[2];
      ROS_INFO("Rosbag name: %s", rosBagName.c_str());
    } else if (strcmp(flag1, "-t") == 0) {
      char* recordMode(argv[2]);
      if (strcmp(recordMode, "jp") == 0) {
        option = 0;
        ROS_INFO("Recording using joint positions");
      } else if (strcmp(recordMode, "tp") == 0) {
        option = 1;
        ROS_INFO("Recording using tool poses");
      } else if (strcmp(recordMode, "tv") == 0) {
        option = 2;
        ROS_INFO("Recording using tool velocities");
      } else if (strcmp(recordMode, "jv") == 0) {
        option = 3;
        ROS_INFO("Recording using joint velocities");
      } else {
        ROS_ERROR(
            "Incorrect recording data type specified: must be jp, tp, tv or "
            "jv.");
        exit(0);
      }
    }
    char* flag(argv[3]);
    if (strcmp(flag, "-n") == 0) {
      rosBagName = argv[4];
      ROS_INFO("Rosbag name: %s", rosBagName.c_str());
    } else if (strcmp(flag, "-t") == 0) {
      char* recordMode(argv[4]);
      if (strcmp(recordMode, "jp") == 0) {
        option = 0;
        ROS_INFO("Recording using joint positions");
      } else if (strcmp(recordMode, "tp") == 0) {
        option = 1;
        ROS_INFO("Recording using tool poses");
      } else if (strcmp(recordMode, "tv") == 0) {
        option = 2;
        ROS_INFO("Recording using tool velocities");
      } else if (strcmp(recordMode, "jv") == 0) {
        option = 3;
        ROS_INFO("Recording using joint velocities");
      } else {
        ROS_ERROR(
            "Incorrect recording data type specified: must be jp, tp, tv or "
            "jv.");
        exit(0);
      }
    }
     else {
      ROS_ERROR("Invalid flag. Usage: %s -n <bag-name> -t <record-type>",
                argv[0]);
      exit(0);
    }
  } else {
    // no args specified
  }
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "wam_Teach");
  ros::NodeHandle n;
  ros::Rate loop_rate(250);
  mkdir("wam_rosbags", S_IRWXU | S_IRWXG | S_IROTH | S_IXOTH);
  std::string rosBagName = "wam.bag";
  int option = 0;
  parseArgs(argc, argv, option, rosBagName);
  rosBagName = "wam_rosbags/" + rosBagName;
  Teach teach(
      rosBagName,
      n.serviceClient<wam_srvs::Idle>("/wam/idle"), option);
  ros::Subscriber wam_jp_sub =
      n.subscribe("/joint_states", 100, &Teach::wam_joint_position_cb,
                  &teach);
  ros::Subscriber wam_jv_sub = n.subscribe("/wam/jointVelocity", 100, &Teach::wam_joint_velocity_cb, &teach);
  ros::Subscriber wam_tp_sub = n.subscribe("/wam/ToolPose", 100, &Teach::wam_tool_pose_cb, &teach);
  ros::Subscriber wam_tv_sub = n.subscribe("/wam/toolVelocity",100, &Teach::wam_tool_velocity_cb, &teach);
  std::string input;
  ROS_INFO("Press any key to start Teaching");
  getline(std::cin, input);
  ROS_INFO("Press any key to stop teaching");
  ros::spinOnce();
  std::thread teachThread(&Teach::start_teaching, &teach);
  teachThread.detach();
  getline(std::cin, input);
  teach.stop_teaching();
}