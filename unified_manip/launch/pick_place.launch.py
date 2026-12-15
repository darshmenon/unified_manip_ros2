"""MoveIt + manager + perception + pick-place for one arm.

  ros2 launch unified_manip pick_place.launch.py arm:=franka cloud_topic:=/camera/depth/color/points
  ros2 launch unified_manip pick_place.launch.py arm:=ur5e fake_joint_states:=false   # with a simulated or real arm
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    arm = LaunchConfiguration('arm')
    return LaunchDescription([
        DeclareLaunchArgument('arm', default_value='ur3'),
        DeclareLaunchArgument('controller', default_value='joint_trajectory'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('fake_joint_states', default_value='true'),
        DeclareLaunchArgument('controllers', default_value='fake', description='fake | ros2_control'),
        DeclareLaunchArgument('cloud_topic', default_value='/camera/depth/color/points'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('unified_manip'), 'launch', 'moveit.launch.py'])),
            launch_arguments={'arm': arm, 'controller': LaunchConfiguration('controller'), 'rviz': LaunchConfiguration('rviz'),
                              'fake_joint_states': LaunchConfiguration('fake_joint_states'),
                              'controllers': LaunchConfiguration('controllers')}.items()),
        Node(package='unified_manip', executable='perception', name='perception', output='screen',
             parameters=[{'arm': arm, 'cloud_topic': LaunchConfiguration('cloud_topic')}]),
        Node(package='unified_manip', executable='pick_place', name='pick_place', output='screen',
             parameters=[{'arm': arm, 'controller': LaunchConfiguration('controller'),
                          'objects_topic': '/perception/objects'}]),
    ])
