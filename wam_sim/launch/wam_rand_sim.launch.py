import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    urdf = os.path.join(get_package_share_directory('wam_sim'),
                       'launch', 'URDF', 'WAM_4DOF.urdf')
    config = os.path.join(get_package_share_directory('wam_sim'),'config','wam_config.rviz')
    return LaunchDescription([
	Node(package='wam_sim', node_executable='wam_sim_rand', output='screen'),
	Node(package='ros1_bridge', node_executable='dynamic_bridge', output='screen', arguments=['--bridge-all-2to1-topics']),
        Node(package='robot_state_publisher', node_executable='robot_state_publisher',
             output='screen', arguments=[urdf]),
        Node(package='rviz2', node_executable='rviz2', output='screen', arguments=[config]),
        ])
