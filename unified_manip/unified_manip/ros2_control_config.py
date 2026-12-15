"""ros2_control for any arm, generated from its URDF and YAML: the <ros2_control> block, the controller parameters,
and the nodes (controller_manager + spawners). Hardware is fake_components/GenericSystem, so no simulator is needed;
the controllers (joint_trajectory_controller, forward_command_controller, joint_state_broadcaster) are the real ones.

Controller names come from the arm YAML: trajectory_topic /<name>/joint_trajectory gives the arm controller <name>,
gripper.topic /<name>/commands gives the gripper controller <name>."""
import os
import re
import tempfile
import xml.etree.ElementTree as ET

import yaml

from . import registry


def _movable(root):
    return [j for j in root.findall('joint')
            if j.get('type') in ('revolute', 'continuous', 'prismatic') and j.find('mimic') is None]


def arm_controller_name(arm):
    return arm.trajectory_topic.strip('/').split('/')[0]


def gripper_controller_name(arm):
    return arm.gripper['topic'].strip('/').split('/')[0] if arm.gripper.get('plugin') == 'joint_position' else None


def inject(urdf_text, arm):
    """Adds a <ros2_control> system with every non-mimic movable joint (the arm, the gripper, any extra joints)."""
    urdf_text = re.sub(r'<ros2_control.*?</ros2_control>', '', urdf_text, flags=re.S)  # vendor blocks (xArm) are replaced
    root = ET.fromstring(urdf_text)
    start = dict(zip(arm.joints, arm.home))
    g = arm.gripper if arm.gripper.get('plugin') == 'joint_position' else {}
    start.update(zip(g.get('joints', []), g.get('open', [])))
    block = ['<ros2_control name="unified_manip" type="system"><hardware>'
             '<plugin>fake_components/GenericSystem</plugin></hardware>']
    for j in _movable(root):
        v = float(start.get(j.get('name'), 0.0))
        block.append(f'<joint name="{j.get("name")}"><command_interface name="position"/>'
                     f'<state_interface name="position"><param name="initial_value">{v}</param></state_interface></joint>')
    block.append('</ros2_control>')
    return urdf_text.replace('</robot>', '\n'.join(block) + '\n</robot>')


def controller_params(arm):
    cm = {'update_rate': 100, 'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'},
          arm_controller_name(arm): {'type': 'joint_trajectory_controller/JointTrajectoryController'}}
    out = {arm_controller_name(arm): {'ros__parameters': {
        'joints': list(arm.joints), 'command_interfaces': ['position'], 'state_interfaces': ['position'],
        'allow_nonzero_velocity_at_trajectory_end': True,
        'constraints': {'goal_time': 0.0, 'stopped_velocity_tolerance': 0.0}}}}
    name = gripper_controller_name(arm)
    if name:
        cm[name] = {'type': 'forward_command_controller/ForwardCommandController'}
        out[name] = {'ros__parameters': {'joints': list(arm.gripper['joints']), 'interface_name': 'position'}}
    return {'controller_manager': {'ros__parameters': cm}, **out}


def _env_with_mock_hardware():
    """pluginlib finds hardware plugins through AMENT_PREFIX_PATH. A workspace overlay that ships its own
    hardware_interface (without the mock hardware library) hides the system one, so put a prefix that has
    libfake_components.so first."""
    prefixes = [p for p in os.environ.get('AMENT_PREFIX_PATH', '').split(':') if p]
    good = next((p for p in prefixes + ['/opt/ros/humble'] if os.path.exists(f'{p}/lib/libfake_components.so')), None)
    if good is None or (prefixes and prefixes[0] == good):
        return None
    return {'AMENT_PREFIX_PATH': ':'.join([good] + [p for p in prefixes if p != good])}


def nodes(arm_name):
    """launch_ros Nodes: ros2_control_node (controller manager) plus the spawners."""
    from launch_ros.actions import Node
    arm = registry.load_arm(arm_name)
    urdf = inject(open(registry.description_paths(arm)[0]).read(), arm)
    f = tempfile.NamedTemporaryFile('w', suffix='.yaml', prefix='unified_manip_controllers_', delete=False)
    yaml.safe_dump(controller_params(arm), f)
    f.close()
    out = [Node(package='controller_manager', executable='ros2_control_node', output='screen',
                parameters=[{'robot_description': urdf}, f.name], additional_env=_env_with_mock_hardware())]
    names = ['joint_state_broadcaster', arm_controller_name(arm)] + ([gripper_controller_name(arm)] if gripper_controller_name(arm) else [])
    for n in names:
        out.append(Node(package='controller_manager', executable='spawner', output='screen',
                        arguments=[n, '--controller-manager', '/controller_manager', '--controller-manager-timeout', '60']))
    return out
