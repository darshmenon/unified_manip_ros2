import importlib

import pytest

MODULES = ['manager_node', 'fake_joint_states', 'perception.pointcloud_node', 'pick_place.node', 'planners.moveit',
           'planners.linear', 'controllers.joint_trajectory', 'controllers.joint_position', 'grippers.none',
           'grippers.joint_position', 'grippers.gripper_action']


@pytest.mark.parametrize('m', MODULES)
def test_import(m):
    importlib.import_module('unified_manip.' + m)
