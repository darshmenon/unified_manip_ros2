import pytest

from unified_manip import registry
from unified_manip.base import ControllerPlugin
from unified_manip.controllers.joint_trajectory import JointTrajectoryController
from unified_manip.planners.linear import LinearPlanner

import os
import glob

ARMS = sorted(glob.glob(os.path.join(os.path.dirname(__file__), '..', 'config', 'arms', '*.yaml')))


@pytest.mark.parametrize('path', ARMS)
def test_arm_configs_load(path):
    arm = registry.load_arm(path)
    assert arm.dof == len(arm.joints) == len(arm.home)


def test_unknown_plugin_raises():
    with pytest.raises(KeyError):
        registry.load_controller('nope', None, None)


def test_builtin_classes_resolve():
    assert registry._load(registry.CONTROLLERS, 'joint_trajectory') is JointTrajectoryController
    assert registry._load(registry.PLANNERS, 'linear') is LinearPlanner


def test_custom_module_class_string():
    cls = registry._load(registry.CONTROLLERS, 'unified_manip.base:ControllerPlugin')
    assert cls is ControllerPlugin
