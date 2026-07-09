"""Native ROS 2 simulation for the WAM (visualization + optional ros2_control).

Replaces the previous ROS 1 launch (which bridged wam_sim_node / bhand_sim_node
and ROS 1 MoveIt via ros1_bridge). No roscore / ros1_bridge is used here.

Two mutually exclusive joint drivers (both would fight over /joint_states):

  * default (use_ros2_control:=false):
        robot_state_publisher + joint_state_publisher_gui + rviz2
        -> jog the joints with the GUI sliders. Works with the URDFs as-is.

  * use_ros2_control:=true:
        robot_state_publisher + rviz2 + a ros2_control mock-hardware stack
        (controller_manager + joint_state_broadcaster + joint_trajectory_controller).
        The <ros2_control> interfaces are generated automatically from the
        selected URDF's movable joints. Command the arm by publishing to
        /joint_trajectory_controller/joint_trajectory (or use
        rqt_joint_trajectory_controller).

Usage:
    ros2 launch wam_sim wam_sim.launch.py dof:=4 bhand:=false fts:=false
    ros2 launch wam_sim wam_sim.launch.py dof:=7 bhand:=true use_ros2_control:=true
"""
import os
import tempfile
import xml.etree.ElementTree as ET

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
    ('0', False, True): 'wam7dof/barrett_hand.urdf',
}

_MOVABLE_JOINT_TYPES = ('revolute', 'continuous', 'prismatic')


def _as_bool(value):
    return str(value).lower() in ('1', 'true')


def _movable_joints(urdf_text):
    root = ET.fromstring(urdf_text)
    return [j.get('name') for j in root.findall('joint')
            if j.get('type') in _MOVABLE_JOINT_TYPES]


def _inject_ros2_control(urdf_text, joints):
    """Append a mock-hardware <ros2_control> block for the given joints."""
    lines = ['<ros2_control name="wam_sim_mock" type="system">',
             '  <hardware>',
             '    <plugin>mock_components/GenericSystem</plugin>',
             '  </hardware>']
    for j in joints:
        lines += [f'  <joint name="{j}">',
                  '    <command_interface name="position"/>',
                  '    <state_interface name="position"/>',
                  '    <state_interface name="velocity"/>',
                  '  </joint>']
    lines.append('</ros2_control>')
    block = '\n'.join(lines) + '\n'
    return urdf_text.replace('</robot>', block + '</robot>')


def _write_controllers_yaml(joints):
    """Write a controller_manager params file for the given joints; return path."""
    joints_yaml = '[' + ', '.join(joints) + ']'
    content = (
        'controller_manager:\n'
        '  ros__parameters:\n'
        '    update_rate: 100\n'
        '    joint_state_broadcaster:\n'
        '      type: joint_state_broadcaster/JointStateBroadcaster\n'
        '    joint_trajectory_controller:\n'
        '      type: joint_trajectory_controller/JointTrajectoryController\n'
        '\n'
        'joint_trajectory_controller:\n'
        '  ros__parameters:\n'
        f'    joints: {joints_yaml}\n'
        '    command_interfaces: [position]\n'
        '    state_interfaces: [position, velocity]\n'
    )
    fd, path = tempfile.mkstemp(prefix='wam_sim_controllers_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        f.write(content)
    return path


def _launch_setup(context, *args, **kwargs):
    dof = LaunchConfiguration('dof').perform(context)
    bhand = _as_bool(LaunchConfiguration('bhand').perform(context))
    fts = _as_bool(LaunchConfiguration('fts').perform(context))
    use_ros2_control = _as_bool(LaunchConfiguration('use_ros2_control').perform(context))

    share = get_package_share_directory('wam_sim')
    urdf_rel = _URDF_BY_CONFIG.get((dof, fts, bhand))
    if urdf_rel is None:
        print('Invalid configuration specified.\n'
              'Usage: ros2 launch wam_sim wam_sim.launch.py '
              'dof:=<4 or 7> fts:=<true/false> bhand:=<true/false> '
              '[use_ros2_control:=<true/false>]')
        return []

    with open(os.path.join(share, 'launch', urdf_rel), 'r') as f:
        urdf_text = f.read()

    rviz_config_name = 'bhand_config.rviz' if dof == '0' else 'wam_config.rviz'
    rviz_config = os.path.join(share, 'config', rviz_config_name)

    if use_ros2_control:
        joints = _movable_joints(urdf_text)
        urdf_text = _inject_ros2_control(urdf_text, joints)
        controllers_yaml = _write_controllers_yaml(joints)
        joint_source = [
            Node(
                package='controller_manager',
                executable='ros2_control_node',
                output='screen',
                parameters=[{'robot_description': urdf_text}, controllers_yaml],
            ),
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['joint_state_broadcaster',
                           '--controller-manager', '/controller_manager'],
            ),
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['joint_trajectory_controller',
                           '--controller-manager', '/controller_manager'],
            ),
        ]
    else:
        # GUI sliders publish /joint_states directly (no ros2_control).
        joint_source = [
            Node(
                package='joint_state_publisher_gui',
                executable='joint_state_publisher_gui',
                output='screen',
                parameters=[{'robot_description': urdf_text}],
            ),
        ]

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': urdf_text}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
        ),
        *joint_source,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dof', default_value='4',
                              description='WAM degrees of freedom: 4, 7, or 0 for standalone hand'),
        DeclareLaunchArgument('bhand', default_value='false',
                              description='Attach a BarrettHand'),
        DeclareLaunchArgument('fts', default_value='false',
                              description='Attach a Force/Torque sensor'),
        DeclareLaunchArgument('use_ros2_control', default_value='false',
                              description='Drive joints with a ros2_control mock-hardware stack '
                                          'instead of joint_state_publisher_gui'),
        OpaqueFunction(function=_launch_setup),
    ])
