#!/usr/bin/env python3
"""Start move_group from an arm's URDF + SRDF and plan a small joint move through the moveit planner plugin.

  python3 tools/check_moveit.py ur3 [franka ...]     (no args = every arm that ships a URDF)
"""
import glob
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import JointState

from ament_index_python.packages import get_package_share_directory
from unified_manip import registry

OMPL = os.path.join(get_package_share_directory('moveit_resources_panda_moveit_config'), 'config', 'ompl_planning.yaml')


def params_for(arm, urdf, srdf):
    ompl = yaml.safe_load(open(OMPL))
    ompl[arm.moveit_group] = {'default_planner_config': 'RRTConnectkConfigDefault',
                              'planner_configs': ['RRTConnectkConfigDefault']}
    return {'/**': {'ros__parameters': {
        'robot_description': open(urdf).read(),
        'robot_description_semantic': open(srdf).read(),
        'robot_description_kinematics': {arm.moveit_group: {
            'kinematics_solver': 'kdl_kinematics_plugin/KDLKinematicsPlugin',
            'kinematics_solver_search_resolution': 0.005, 'kinematics_solver_timeout': 0.05,
            'position_only_ik': arm.dof < 6}},
        'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl', 'ompl': ompl,
        'publish_robot_description_semantic': True,
        'use_sim_time': False,
    }}}


def check(name):
    arm = registry.load_arm(name)
    paths = registry.description_paths(arm)
    if not paths:
        return 'SKIP (no URDF)'
    tmp = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
    yaml.safe_dump(params_for(arm, *paths), tmp)
    tmp.close()
    log = open(f'/tmp/claude-1000/move_group_{name}.log', 'w')
    mg = subprocess.Popen(['ros2', 'run', 'moveit_ros_move_group', 'move_group', '--ros-args', '--params-file', tmp.name],
                          stdout=log, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
    import xml.etree.ElementTree as ET
    movable = [j.get('name') for j in ET.parse(paths[0]).getroot().findall('joint')
               if j.get('type') in ('revolute', 'continuous', 'prismatic') and j.find('mimic') is None]
    extra = [j for j in movable if j not in arm.joints]  # e.g. gripper joints a real driver would also publish
    node = Node('check_' + name)
    pub = node.create_publisher(JointState, '/joint_states', 10)
    stop = threading.Event()

    def spin_pub():
        while not stop.is_set():
            pub.publish(JointState(name=arm.joints + extra, position=[float(x) for x in arm.home] + [0.0] * len(extra)))
            time.sleep(0.05)
    threading.Thread(target=spin_pub, daemon=True).start()
    threading.Thread(target=lambda: rclpy.spin(node), daemon=True).start()
    try:
        planner = registry.load_planner('moveit', node, arm)
        goal = list(arm.home)
        goal[0] += 0.2
        goal[1] += 0.1
        planner.client.wait_for_server(timeout_sec=60.0)  # big meshes make move_group slow to start
        time.sleep(3)
        res = planner.plan(list(arm.home), goal)
        if res is None:
            return 'FAIL (no plan; see ' + log.name + ')'
        return f'OK ({len(res[0])} waypoints, {res[1][-1]:.2f}s)'
    finally:
        stop.set()
        os.killpg(os.getpgid(mg.pid), signal.SIGINT)
        node.destroy_node()
        os.unlink(tmp.name)


if __name__ == '__main__':
    rclpy.init()
    cfg = os.path.join(get_package_share_directory('unified_manip'), 'config', 'arms')
    if len(sys.argv) == 2:  # one arm per process: rclpy's global executor cannot be reused
        print(f'{sys.argv[1]:18s} {check(sys.argv[1])}', flush=True)
        os._exit(0)
    names = sys.argv[1:] or [os.path.basename(p)[:-5] for p in sorted(glob.glob(cfg + '/*.yaml'))]
    for n in names:
        subprocess.run([sys.executable, __file__, n])
