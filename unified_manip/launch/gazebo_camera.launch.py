"""Gazebo (headless by default) tabletop world with an overhead RGB-D camera, bridged to ROS 2.

  ros2 launch unified_manip gazebo_camera.launch.py arm:=franka     # headless, arm posed at home, cameras on /camera/* and /overview
  ros2 launch unified_manip gazebo_camera.launch.py headless:=false # with the Gazebo window

Topics: /camera/image, /camera/depth_image, /camera/points (PointCloud2, frame camera_link), /overview (1920x1080 RGB).
Use the cloud with perception:  ros2 launch unified_manip pick_place.launch.py arm:=franka cloud_topic:=/camera/points
The world frame is the arm base frame (table top z=0, objects ~0.45 m ahead); a static TF base_link -> camera_link is published.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from unified_manip import registry
from unified_manip.gazebo_world import write_world


def _setup(context):
    arm_name = LaunchConfiguration('arm').perform(context)
    world, info = write_world(arm_name)
    base_frame = LaunchConfiguration('base_frame').perform(context) or (registry.load_arm(arm_name).base_link if arm_name else 'base_link')
    headless = LaunchConfiguration('headless').perform(context) == 'true'
    flags = '-s -r --headless-rendering' if headless else '-r'
    gz = ExecuteProcess(cmd=['gz', 'sim', *flags.split(), '-v', '2', world], output='screen',
                        additional_env={'GZ_IP': '127.0.0.1'})
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen', arguments=[
        '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
        '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
        '/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        '/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        '/overview@sensor_msgs/msg/Image[gz.msgs.Image',
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])
    # camera pose in the arm base frame (matches the SDF): x=0.45 y=0 z=1.0, pitched 90 degrees to look down
    tf = Node(package='tf2_ros', executable='static_transform_publisher',
              arguments=['--x', str(info['object_x']), '--y', str(info['object_y']), '--z', str(info['camera_z']), '--roll', '0', '--pitch', '1.5708', '--yaw', '0',
                         '--frame-id', base_frame, '--child-frame-id', 'camera_link'])
    out = [gz, bridge, tf]
    if arm_name and LaunchConfiguration('sync').perform(context) == 'true':  # arm follows /joint_states
        out.append(Node(package='unified_manip', executable='gazebo_sync', output='screen', parameters=[{'arm': arm_name}]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('arm', default_value='', description='arm to show in the scene (any with a URDF); empty = no arm'),
        DeclareLaunchArgument('sync', default_value='true', description='move the arm in Gazebo from /joint_states'),
        DeclareLaunchArgument('base_frame', default_value='', description="defaults to the arm's base_link"),
        OpaqueFunction(function=_setup),
    ])
