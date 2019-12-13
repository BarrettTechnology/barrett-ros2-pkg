import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, EnvironmentVariable
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
import subprocess


def generate_launch_description():  #launch ROS2 Nodes
  DeclareLaunchArgument('dof', default_value="4", description="WAM DOF")
  DeclareLaunchArgument('fts', default_value="0", description="FTS")
  DeclareLaunchArgument('bhand', default_value="0", description="BarrettHand")
  DeclareLaunchArgument('mono_camera', default_value="0", description="Perception Palm Mono Camera")
  DeclareLaunchArgument('stereo_camera', default_value="0", description="Perception Palm Stereo Camera")
  if LaunchConfiguration('dof') == "4":    
    p1 = subprocess.Popen(['roslaunch' , 'wam_sim_node', 'wam_sim_node.launch', '4dof:=1']) #launch sim node for ROS1
  else:
      p1 = subprocess.Popen(['roslaunch' , 'wam_sim_node', 'wam_sim_node.launch', '7dof:=1']) #launch sim node for ROS1
  return LaunchDescription([Node(package="ros1_bridge", node_executable="dynamic_bridge", output="screen", arguments=["--bridge-all-topics", "__log_disable_rosout:=true"]),]) #launch ROS1 bridge for all topics except rosout (for fastRTPS).


