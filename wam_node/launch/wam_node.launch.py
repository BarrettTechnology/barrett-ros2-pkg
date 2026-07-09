"""Launch the WAM hardware node (native ROS 2).

The wam_node is a native rclcpp node, so no roscore / ros1_bridge is required
(unlike the earlier ROS 1 -> ROS 2 bridging launch file).

The node auto-detects the connected hardware from the CAN bus -- the WAM DOF
(3/4/7), whether a BarrettHand is present, and whether a Force/Torque sensor is
present (see main() in src/wam_node.cpp). The dof/bhand/fts/mono_camera/
stereo_camera arguments below are therefore accepted for parity with the
simulation launch (wam_sim wam_sim.launch.py) but do NOT change the hardware
node's behaviour. Cameras are driven by the separate perception_palm_mono/
perception_palm_stereo launch files, not by wam_node.

The node is started as a child process (ros2 run) rather than a launch Node
action so that it inherits this terminal's stdin. libbarrett prompts the
operator to zero the WAM ("... press [Enter]"), and ros2 launch's process
actions do not forward interactive stdin.
"""
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction


def _run_wam_node(context, *args, **kwargs):
    # Run natively (no ros1_bridge). Running as a child process of the launch
    # process keeps this terminal's stdin/stdout attached, so libbarrett's
    # interactive zeroing prompt and other on-screen output work as expected.
    # (ros2 launch's Node/ExecuteProcess actions do not forward interactive
    # stdin.) Executed via OpaqueFunction so `--show-args` and argument
    # validation do not start the node.
    try:
        subprocess.run(['ros2', 'run', 'wam_node', 'wam_node'])
    except KeyboardInterrupt:
        pass
    return []


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'dof', default_value='4',
            description='WAM degrees of freedom (auto-detected from CAN; accepted for parity with wam_sim)'),
        DeclareLaunchArgument(
            'bhand', default_value='false',
            description='BarrettHand present (auto-detected from CAN)'),
        DeclareLaunchArgument(
            'fts', default_value='false',
            description='Force/Torque sensor present (auto-detected from CAN)'),
        DeclareLaunchArgument(
            'mono_camera', default_value='false',
            description='Unused by wam_node; see perception_palm_mono.launch.py'),
        DeclareLaunchArgument(
            'stereo_camera', default_value='false',
            description='Unused by wam_node; see perception_palm_stereo.launch.py'),
        OpaqueFunction(function=_run_wam_node),
    ])
