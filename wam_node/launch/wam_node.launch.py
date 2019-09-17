
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description(): 
    return LaunchDescription([
        Node(package="wam_node", node_executable="wam_node", output="screen"),
	Node(package="ros1_bridge", node_executable="dynamic_bridge", output="screen", arguments=["--bridge-all-topics", "__log_disable_rosout:=true"]),
        ])


