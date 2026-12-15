"""Name -> plugin class. Built-ins are listed here; extra plugins load from 'module:Class' strings."""
import importlib
import os

import yaml

from .base import ArmConfig

CONTROLLERS = {
    'joint_trajectory': 'unified_manip.controllers.joint_trajectory:JointTrajectoryController',
    'joint_position': 'unified_manip.controllers.joint_position:JointPositionController',
}
PLANNERS = {
    'linear': 'unified_manip.planners.linear:LinearPlanner',
    'moveit': 'unified_manip.planners.moveit:MoveItPlanner',
}


GRIPPERS = {
    'none': 'unified_manip.grippers.none:NoGripper',
    'joint_position': 'unified_manip.grippers.joint_position:JointPositionGripper',
    'gripper_action': 'unified_manip.grippers.gripper_action:GripperActionGripper',
}


def _load(table, name):
    spec = table.get(name, name)  # a name not in the table is treated as 'module:Class'
    if ':' not in spec:
        raise KeyError(f"unknown plugin '{name}'; known: {sorted(table)}")
    module, cls = spec.split(':')
    return getattr(importlib.import_module(module), cls)


def load_controller(name, node, arm):
    return _load(CONTROLLERS, name)(node, arm)


def load_planner(name, node, arm):
    return _load(PLANNERS, name)(node, arm)


def load_gripper(arm, node):
    return _load(GRIPPERS, arm.gripper.get('plugin', 'none'))(node, arm)


def load_arm(name_or_path):
    path = name_or_path
    if not os.path.isfile(path):
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('unified_manip'), 'config', 'arms', f'{name_or_path}.yaml')
    with open(path) as f:
        return ArmConfig(**yaml.safe_load(f))


def description_paths(arm):
    """Absolute (urdf, srdf) for an arm, or None where the arm ships without a description."""
    if not arm.urdf:
        return None
    from ament_index_python.packages import get_package_share_directory
    base = get_package_share_directory('unified_manip_description')
    return os.path.join(base, arm.urdf), os.path.join(base, arm.srdf)
