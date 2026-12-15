"""One node, any arm. Parameters `arm`, `controller`, `planner` pick the config and plugins;
changing `controller` or `planner` at runtime swaps the plugin without a restart.

  ros2 param set /manip_manager controller joint_position
  ros2 topic pub --once /manip_manager/goal std_msgs/Float64MultiArray "{data: [...]}"
  ros2 topic pub --once /manip_manager/go_home std_msgs/Empty
"""
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray

from . import registry


class Manager(Node):
    def __init__(self):
        super().__init__('manip_manager')
        self.declare_parameter('arm', 'ur3')
        self.declare_parameter('controller', 'joint_trajectory')
        self.declare_parameter('planner', 'linear')
        self.arm = registry.load_arm(self.get_parameter('arm').value)
        self.q = None
        self.controller = registry.load_controller(self.get_parameter('controller').value, self, self.arm)
        self.planner = registry.load_planner(self.get_parameter('planner').value, self, self.arm)
        cb = ReentrantCallbackGroup()  # planners block while waiting, so callbacks must run in parallel
        self.create_subscription(JointState, self.arm.joint_states_topic, self._on_js, 10, callback_group=cb)
        self.create_subscription(Float64MultiArray, '~/goal', self._on_goal, 10, callback_group=cb)
        self.create_subscription(Empty, '~/go_home', lambda _: self.move(self.arm.home), 10, callback_group=cb)
        self.add_on_set_parameters_callback(self._on_params)
        self.get_logger().info(f'arm={self.arm.name} controller={self.controller.__class__.__name__} '
                               f'planner={self.planner.__class__.__name__}')

    def _on_js(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in self.arm.joints):
            self.q = [pos[j] for j in self.arm.joints]

    def _on_goal(self, msg):
        self.move(list(msg.data))

    def move(self, goal):
        if self.q is None:
            self.get_logger().warn('no joint_states yet')
            return
        if len(goal) != self.arm.dof:
            self.get_logger().error(f'goal has {len(goal)} values, {self.arm.name} needs {self.arm.dof}')
            return
        plan = self.planner.plan(self.q, goal)
        if plan is None:
            self.get_logger().error('planning failed')
            return
        self.controller.execute(*plan)

    def _on_params(self, params):
        try:
            for p in params:
                if p.name == 'controller':
                    new = registry.load_controller(p.value, self, self.arm)
                    self.controller.shutdown()
                    self.controller = new
                elif p.name == 'planner':
                    new = registry.load_planner(p.value, self, self.arm)
                    self.planner.shutdown()
                    self.planner = new
                elif p.name == 'arm' and p.value != self.arm.name:
                    return SetParametersResult(successful=False, reason='arm is fixed at startup')
        except Exception as e:  # unknown plugin name etc.
            return SetParametersResult(successful=False, reason=str(e))
        return SetParametersResult(successful=True)


def main():
    rclpy.init()
    node = Manager()
    try:
        ex = MultiThreadedExecutor(num_threads=4)
        ex.add_node(node)
        ex.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()
