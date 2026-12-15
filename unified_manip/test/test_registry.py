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


DESC = os.path.join(os.path.dirname(__file__), '..', '..', 'unified_manip_description')


@pytest.mark.parametrize('path', [p for p in ARMS if 'urdf:' in open(p).read()])
def test_urdf_srdf_match_arm(path):
    import xml.etree.ElementTree as ET
    arm = registry.load_arm(path)
    urdf = ET.parse(os.path.join(DESC, arm.urdf)).getroot()
    joints = {j.get('name') for j in urdf.iter('joint')}
    assert set(arm.joints) <= joints
    assert os.path.isfile(os.path.join(DESC, arm.srdf))
    for m in urdf.iter('mesh'):  # every mesh resolves inside the repo
        rel = m.get('filename').replace('package://unified_manip_description/', '')
        assert os.path.isfile(os.path.join(DESC, rel)), rel


@pytest.mark.parametrize('path', [p for p in ARMS if 'urdf:' in open(p).read()])
def test_moveit_group_exists_in_srdf(path):
    import xml.etree.ElementTree as ET
    arm = registry.load_arm(path)
    groups = {g.get('name') for g in ET.parse(os.path.join(DESC, arm.srdf)).getroot().iter('group')}
    assert arm.moveit_group in groups, f'{arm.moveit_group} not in {groups}'


@pytest.mark.parametrize('path', [p for p in ARMS if 'urdf:' in open(p).read()])
def test_srdf_robot_name_matches_urdf(path):
    import xml.etree.ElementTree as ET
    arm = registry.load_arm(path)
    u = ET.parse(os.path.join(DESC, arm.urdf)).getroot().get('name')
    s = ET.parse(os.path.join(DESC, arm.srdf)).getroot().get('name')
    assert u == s


@pytest.mark.parametrize('path', [p for p in ARMS if 'gripper:' in open(p).read()])
def test_gripper_joints_exist_in_urdf(path):
    import xml.etree.ElementTree as ET
    arm = registry.load_arm(path)
    joints = {j.get('name') for j in ET.parse(os.path.join(DESC, arm.urdf)).getroot().iter('joint')}
    g = arm.gripper
    assert set(g['joints']) <= joints
    assert len(g['open']) == len(g['closed']) == len(g['joints'])
    assert g['plugin'] in registry.GRIPPERS


@pytest.mark.parametrize('path', [p for p in ARMS if 'urdf:' in open(p).read()])
def test_ros2_control_config(path):
    import xml.etree.ElementTree as ET
    from unified_manip import ros2_control_config as rc
    arm = registry.load_arm(path)
    text = rc.inject(open(os.path.join(DESC, arm.urdf)).read(), arm)
    block = ET.fromstring(text).find('ros2_control')
    declared = {j.get('name') for j in block.findall('joint')}
    assert set(arm.joints) <= declared
    params = rc.controller_params(arm)
    assert rc.arm_controller_name(arm) in params['controller_manager']['ros__parameters']
    if arm.gripper:
        assert set(arm.gripper['joints']) <= declared
        assert rc.gripper_controller_name(arm) in params
