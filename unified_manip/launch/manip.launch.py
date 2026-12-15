from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from unified_manip import registry


def _setup(context):
    arm = registry.load_arm(LaunchConfiguration('arm').perform(context))
    nodes = [Node(package='unified_manip', executable='manager', output='screen', parameters=[{
        'arm': LaunchConfiguration('arm'),
        'controller': LaunchConfiguration('controller'),
        'planner': LaunchConfiguration('planner'),
        'use_sim_time': True,
    }])]
    paths = registry.description_paths(arm)
    if paths and LaunchConfiguration('robot_state_publisher').perform(context) == 'true':
        with open(paths[0]) as f:
            nodes.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                              parameters=[{'robot_description': f.read(), 'use_sim_time': True}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('arm', default_value='ur3', description='arm yaml name or path'),
        DeclareLaunchArgument('controller', default_value='joint_trajectory'),
        DeclareLaunchArgument('planner', default_value='linear'),
        DeclareLaunchArgument('robot_state_publisher', default_value='false',
                              description='publish TF from the arm URDF in unified_manip_description'),
        OpaqueFunction(function=_setup),
    ])
