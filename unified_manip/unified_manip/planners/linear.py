from ..base import PlannerPlugin


class LinearPlanner(PlannerPlugin):
    """Straight-line joint interpolation at a fixed max joint speed. No collision checking."""

    def __init__(self, node, arm):
        super().__init__(node, arm)
        node.declare_parameter('linear.max_speed', 0.5)  # rad/s
        node.declare_parameter('linear.steps', 20)

    def plan(self, start, goal):
        speed = self.node.get_parameter('linear.max_speed').value
        steps = int(self.node.get_parameter('linear.steps').value)
        dist = max(abs(g - s) for s, g in zip(start, goal))
        total = max(dist / speed, 0.5)
        wps, times = [], []
        for i in range(1, steps + 1):
            a = i / steps
            wps.append([s + a * (g - s) for s, g in zip(start, goal)])
            times.append(total * a)
        return wps, times
