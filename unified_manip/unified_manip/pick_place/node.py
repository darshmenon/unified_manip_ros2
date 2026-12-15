"""Pick-and-place for any arm: MoveIt pose goals + the arm's controller and gripper plugins.

  ros2 launch unified_manip pick_place.launch.py arm:=franka
  ros2 topic pub --once /pick_place/pick_first std_msgs/msg/Empty "{}"      # pick the top-most detected object
  ros2 topic pub --once /pick_place/goal geometry_msgs/msg/PoseArray "{header: {frame_id: panda_link0}, poses: [...]}"   # [pick, place]
"""
import threading
import time

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty, String

from .. import registry
from .grasp import pick_place_steps


class PickPlace(Node):
    def __init__(self):
        super().__init__('pick_place')
        self.declare_parameter('arm', 'ur3')
        self.declare_parameter('controller', 'joint_trajectory')
        self.declare_parameter('objects_topic', '/perception/objects')
        self.declare_parameter('place_xyz', [0.4, -0.3, 0.0])  # where the object's top should end up
        self.declare_parameter('approach', 0.12)
        self.declare_parameter('grasp_depth', 0.02)
        self.declare_parameter('lift', 0.12)
        self.arm = registry.load_arm(self.get_parameter('arm').value)
        self.controller = registry.load_controller(self.get_parameter('controller').value, self, self.arm)
        self.planner = registry.load_planner('moveit', self, self.arm)
        self.gripper = registry.load_gripper(self.arm, self)
        self.status = self.create_publisher(String, '~/status', 10)
        self.objects = None
        self.busy = threading.Lock()
        cb = ReentrantCallbackGroup()
        self.create_subscription(PoseArray, self.get_parameter('objects_topic').value, self._on_objects, 1, callback_group=cb)
        self.create_subscription(PoseArray, '~/goal', self._on_goal, 1, callback_group=cb)
        self.create_subscription(Empty, '~/pick_first', self._on_pick_first, 1, callback_group=cb)

    def _on_objects(self, msg):
        self.objects = msg

    def _on_pick_first(self, _):
        if not self.objects or not self.objects.poses:
            return self._say('FAIL no objects detected')
        self._start(self.objects.poses[0], None)

    def _on_goal(self, msg):
        if not msg.poses:
            return self._say('FAIL empty PoseArray')
        self._start(msg.poses[0], msg.poses[1] if len(msg.poses) > 1 else None)

    def _start(self, pick, place):
        threading.Thread(target=self.run, args=(pick, place), daemon=True).start()

    def _say(self, text):
        self.get_logger().info(text)
        self.status.publish(String(data=text))

    def run(self, pick, place):
        if not self.busy.acquire(blocking=False):
            return self._say('FAIL already running')
        try:
            p = self.get_parameter
            pq = [pick.orientation.x, pick.orientation.y, pick.orientation.z, pick.orientation.w]
            pp = [pick.position.x, pick.position.y, pick.position.z]
            if place is not None:
                lp, lq = [place.position.x, place.position.y, place.position.z], \
                    [place.orientation.x, place.orientation.y, place.orientation.z, place.orientation.w]
            else:
                lp, lq = list(p('place_xyz').value), self.arm.grasp_orientation
            steps = pick_place_steps(pp, pq, lp, lq, p('approach').value, p('grasp_depth').value, p('lift').value,
                                     float(self.arm.gripper.get('tcp_offset', 0.0)))
            for s in steps:
                if s.position is not None:
                    plan = None
                    for attempt in range(3):  # sampling-based planning occasionally misses a tight pose goal
                        plan = self.planner.plan_pose(s.position, s.quaternion)
                        if plan is not None:
                            break
                        self.get_logger().warn(f'{s.name}: planning attempt {attempt + 1} failed')
                    if plan is None:
                        return self._say(f'FAIL at {s.name}: no plan to {[round(v, 3) for v in s.position]}')
                    self.controller.execute(*plan)
                    time.sleep(plan[1][-1] + 0.3)
                if s.gripper:
                    getattr(self.gripper, s.gripper)()
                    time.sleep(0.8)
                self._say(f'ok {s.name}')
            self._say('DONE')
        finally:
            self.busy.release()


def main():
    rclpy.init()
    node = PickPlace()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    ex.spin()
