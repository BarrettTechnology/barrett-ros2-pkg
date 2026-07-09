"""Native ROS 2 launch for the Perception Palm with a single (mono) camera.

Converted from the ROS 1 launch (which bridged perception_palm.launch via
ros1_bridge). No roscore / ros1_bridge is used here.

Starts natively:
  * usb_cam       - the mono camera stream (replaces ROS 1 uvc_camera)
  * static TF     - map -> fixed_frame (replaces ROS 1 tf static_transform_publisher)
  * rviz2         - visualization

NOT started: perception_palm_node (the IR range-finder / LED / laser driver in
src/perception_palm/src/palm_mcp.cpp). That node is still ROS 1 (roscpp) and has
no ROS 2 port; see the commented block below. Until it is ported to rclcpp the
IR/LED/laser features are unavailable natively.

Usage:
    ros2 launch wam_node perception_palm_mono.launch.py
    ros2 launch wam_node perception_palm_mono.launch.py video_device:=/dev/video0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    video_device = LaunchConfiguration('video_device')
    image_width = LaunchConfiguration('image_width')
    image_height = LaunchConfiguration('image_height')
    framerate = LaunchConfiguration('framerate')

    return LaunchDescription([
        DeclareLaunchArgument('video_device', default_value='/dev/video2',
                              description='V4L2 device for the mono camera'),
        DeclareLaunchArgument('image_width', default_value='1600',
                              description='Camera image width in pixels'),
        DeclareLaunchArgument('image_height', default_value='1200',
                              description='Camera image height in pixels'),
        DeclareLaunchArgument('framerate', default_value='30.0',
                              description='Camera frame rate (Hz)'),

        # Mono camera -> /perception_palm/image_raw
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='uvc_camera_mono',
            namespace='perception_palm',
            output='screen',
            parameters=[{
                'video_device': video_device,
                'image_width': image_width,
                'image_height': image_height,
                'framerate': framerate,
                'frame_id': 'monocular_camera',
                'pixel_format': 'yuyv',
            }],
        ),

        # map -> fixed_frame static transform (ROS 2 tf2_ros)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='fixed_frame',
            arguments=['--x', '0', '--y', '0', '--z', '0',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'map', '--child-frame-id', 'fixed_frame'],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz',
            output='screen',
        ),

        # TODO: port perception_palm_node (src/perception_palm/src/palm_mcp.cpp)
        # from roscpp to rclcpp, then enable it here. It publishes the IR range
        # (sensor_msgs/Range) and offers the LED/laser control services.
        # Node(
        #     package='perception_palm',
        #     executable='perception_palm_node',
        #     name='perception_palm_node',
        #     namespace='perception_palm',
        #     output='screen',
        # ),
    ])
