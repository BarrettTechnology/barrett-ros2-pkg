import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import subprocess


p1 = subprocess.Popen(['roslaunch' , 'wam_moveit_node', 'wam_moveit_node.launch', '4dof:=0', '7dof:=0', '7dofhand:=0', '4dofhand:=0',  '4doffts:=0', '7doffts:=0', '7dofhandfts:=1', '4dofhandfts:=0']) #launch moveit node for ROS1



def generate_launch_description():  #launch ROS2 Nodes
    urdf = os.path.join(get_package_share_directory('wam_sim'),
                       'launch', 'URDF', 'WAM_4DOF.urdf')
    config = os.path.join(get_package_share_directory('wam_sim'),'config','wam_config.rviz')
    return LaunchDescription([
		Node(package="ros1_bridge", node_executable="dynamic_bridge", output="screen", arguments=["--bridge-all-topics", "__log_disable_rosout:=true"]),
#Node(package="wam_node", node_executable="wam_node_sim", arguments=["4"], output="screen"), 
      #  Node(package="robot_state_publisher", node_executable="robot_state_publisher",
        #     output="screen", arguments=[urdf]),
        ])


