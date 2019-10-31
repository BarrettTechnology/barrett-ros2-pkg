import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import subprocess


p1 = subprocess.Popen(['roslaunch' , 'wam_sim_node', 'wam_sim_node.launch', '4dof:=0', '7dof:=0', '7dofhand:=0', '4dofhand:=0',  '4doffts:=0', '7doffts:=0', '7dofhandfts:=0', '4dofhandfts:=0', 'hand:=0', 'stereocamera7:=1']) #launch moveit node for ROS1



def generate_launch_description():  #launch ROS2 Nodes
  return LaunchDescription([Node(package="ros1_bridge", node_executable="dynamic_bridge", output="screen", arguments=["--bridge-all-topics", "__log_disable_rosout:=true"]),]) #launch ROS1 bridge for all topics except rosout (for fastRTPS).


