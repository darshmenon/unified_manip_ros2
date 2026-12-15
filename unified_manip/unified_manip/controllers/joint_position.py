from std_msgs.msg import Float64MultiArray

from ..base import ControllerPlugin


class JointPositionController(ControllerPlugin):
    """Streams waypoints to a forward_command_controller (position), paced by wall time."""

    def __init__(self, node, arm):
        super().__init__(node, arm)
        self.pub = node.create_publisher(Float64MultiArray, arm.position_topic, 10)
        self._timer = None

    def execute(self, waypoints, times):
        if self._timer:
            self._timer.cancel()
        start = self.node.get_clock().now()

        def tick():
            elapsed = (self.node.get_clock().now() - start).nanoseconds * 1e-9
            idx = next((i for i, t in enumerate(times) if t >= elapsed), len(times) - 1)
            self.pub.publish(Float64MultiArray(data=[float(x) for x in waypoints[idx]]))
            if elapsed > times[-1]:
                self._timer.cancel()

        self._timer = self.node.create_timer(0.02, tick)

    def shutdown(self):
        if self._timer:
            self._timer.cancel()
        self.node.destroy_publisher(self.pub)
