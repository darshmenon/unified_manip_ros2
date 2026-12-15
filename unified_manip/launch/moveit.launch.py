"""move_group + manager (moveit planner) for any arm in unified_manip_description.

  ros2 launch unified_manip moveit.launch.py arm:=franka
  ros2 launch unified_manip moveit.launch.py arm:=ur5e controllers:=ros2_control               # real ros2_control controllers, mock hardware
  ros2 launch unified_manip moveit.launch.py arm:=ur5e rviz:=true fake_joint_states:=false   # with a real or simulated arm
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from unified_manip import registry, ros2_control_config


def _setup(context):
    arm_name = LaunchConfiguration('arm').perform(context)
    arm = registry.load_arm(arm_name)
    paths = registry.description_paths(arm)
    if not paths:
        raise RuntimeError(f"arm '{arm_name}' has no URDF/SRDF in unified_manip_description yet")
    urdf, srdf = (open(p).read() for p in paths)
    ompl = yaml.safe_load(open(os.path.join(get_package_share_directory('unified_manip'), 'config', 'ompl_planning.yaml')))
    ompl[arm.moveit_group] = {'default_planner_config': 'RRTConnectkConfigDefault',
                              'planner_configs': ['RRTConnectkConfigDefault']}
    moveit = {
        'robot_description': urdf,
        'robot_description_semantic': srdf,
        'robot_description_kinematics': {arm.moveit_group: {
            'kinematics_solver': 'kdl_kinematics_plugin/KDLKinematicsPlugin',
            'kinematics_solver_search_resolution': 0.005, 'kinematics_solver_timeout': 0.05,
            'position_only_ik': arm.dof < 6}},
        'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl', 'ompl': ompl,
        'publish_robot_description_semantic': True,
    }
    nodes = [
        Node(package='moveit_ros_move_group', executable='move_group', output='screen', parameters=[moveit]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        Node(package='unified_manip', executable='manager', output='screen', parameters=[{
            'arm': arm_name, 'planner': 'moveit', 'controller': LaunchConfiguration('controller')}]),
        *(ros2_control_config.nodes(arm_name) if LaunchConfiguration('controllers').perform(context) == 'ros2_control' else
          [Node(package='unified_manip', executable='fake_joint_states', parameters=[{'arm': arm_name}],
                condition=IfCondition(LaunchConfiguration('fake_joint_states')))]),
        Node(package='rviz2', executable='rviz2', output='log', condition=IfCondition(LaunchConfiguration('rviz')),
             parameters=[moveit]),
    ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('arm', default_value='ur3'),
        DeclareLaunchArgument('controller', default_value='joint_trajectory'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('controllers', default_value='fake',
                              description="fake = tiny kinematic stand-in, ros2_control = controller_manager with mock hardware and the real controllers"),
        DeclareLaunchArgument('fake_joint_states', default_value='true',
                              description='publish the home pose on /joint_states (turn off with a real or simulated arm)'),
        OpaqueFunction(function=_setup),
    ])
