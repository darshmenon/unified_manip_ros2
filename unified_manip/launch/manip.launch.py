from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('arm', default_value='ur3', description='ur3 | franka | xarm6 | path to arm yaml'),
        DeclareLaunchArgument('controller', default_value='joint_trajectory'),
        DeclareLaunchArgument('planner', default_value='linear'),
        Node(package='unified_manip', executable='manager', output='screen', parameters=[{
            'arm': LaunchConfiguration('arm'),
            'controller': LaunchConfiguration('controller'),
            'planner': LaunchConfiguration('planner'),
            'use_sim_time': True,
        }]),
    ])
