"""Native ROS 2 visualization sim for the WAM ("empty" sim).

Loads a static WAM/BarrettHand URDF into robot_state_publisher, publishes
default joint states with joint_state_publisher so the model has valid TF, and
opens rviz2. No ROS 1 / ros1_bridge and no physics or MoveIt (see
wam_sim.launch.py for the full simulation).

Usage:
    ros2 launch wam_sim wam_empty_sim.launch.py dof:=<4|7> bhand:=<true|false> fts:=<true|false>
    ros2 launch wam_sim wam_empty_sim.launch.py bhand:=true          # standalone hand
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# (dof, fts, bhand) -> URDF file (relative to <share>/wam_sim/launch)
_URDF_BY_CONFIG = {
    ('4', False, False): 'wam4dof/wam4dof.urdf',
    ('7', False, False): 'wam7dof/wam7dof.urdf',
    ('4', True, False): 'wam4dof/wam4dof_fts.urdf',
    ('7', True, False): 'wam7dof/wam7dof_fts.urdf',
    ('4', False, True): 'wam4dof/wam4dof_hand.urdf',
    ('7', False, True): 'wam7dof/wam7dof_hand.urdf',
    ('4', True, True): 'wam4dof/wam4dof_hand_fts.urdf',
    ('7', True, True): 'wam7dof/wam7dof_hand_fts.urdf',
    # Standalone BarrettHand (no arm): dof:=0 bhand:=true
    ('0', False, True): 'wam7dof/barrett_hand.urdf',
}


def _as_bool(value):
    return str(value).lower() in ('1', 'true')


def _launch_setup(context, *args, **kwargs):
    dof = LaunchConfiguration('dof').perform(context)
    bhand = _as_bool(LaunchConfiguration('bhand').perform(context))
    fts = _as_bool(LaunchConfiguration('fts').perform(context))

    share = get_package_share_directory('wam_sim')
    urdf_rel = _URDF_BY_CONFIG.get((dof, fts, bhand))
    if urdf_rel is None:
        print('Invalid configuration specified.\n'
              'Usage: ros2 launch wam_sim wam_empty_sim.launch.py '
              'dof:=<4 or 7> fts:=<true/false> bhand:=<true/false>')
        return []

    urdf_path = os.path.join(share, 'launch', urdf_rel)
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    # Standalone hand uses its own rviz config; everything else uses wam_config.
    rviz_config_name = 'bhand_config.rviz' if dof == '0' else 'wam_config.rviz'
    rviz_config = os.path.join(share, 'config', rviz_config_name)

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        # Publishes default (zero) joint states so the movable joints get TF.
        # Swap 'joint_state_publisher' -> 'joint_state_publisher_gui' to jog joints.
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dof', default_value='4',
                              description='WAM degrees of freedom: 4, 7, or 0 for standalone hand'),
        DeclareLaunchArgument('bhand', default_value='false',
                              description='Attach a BarrettHand'),
        DeclareLaunchArgument('fts', default_value='false',
                              description='Attach a Force/Torque sensor'),
        OpaqueFunction(function=_launch_setup),
    ])
