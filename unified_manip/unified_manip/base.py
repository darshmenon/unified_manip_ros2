"""Plugin interfaces. Every arm is described by an ArmConfig; plugins never hard-code an arm."""
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import List


@dataclass
class ArmConfig:
    name: str
    joints: List[str]
    trajectory_topic: str
    position_topic: str = ''
    joint_states_topic: str = '/joint_states'
    moveit_group: str = ''
    home: List[float] = field(default_factory=list)
    urdf: str = ''  # path relative to unified_manip_description/share
    srdf: str = ''
    base_link: str = ''
    tip_link: str = ''
    grasp_orientation: List[float] = field(default_factory=lambda: [1.0, 0.0, 0.0, 0.0])  # x y z w, tool pointing down
    object_x: float = 0.45  # where the demo objects and camera sit in front of the arm (Gazebo world)
    gripper: dict = field(default_factory=dict)  # {plugin: none|joint_position|gripper_action, ...}

    @property
    def dof(self):
        return len(self.joints)


class ControllerPlugin(ABC):
    """Sends a planned joint trajectory to the robot."""

    def __init__(self, node, arm: ArmConfig):
        self.node = node
        self.arm = arm

    @abstractmethod
    def execute(self, waypoints: List[List[float]], times: List[float]) -> None:
        """waypoints: list of joint vectors; times: seconds from start for each."""

    def shutdown(self):
        pass


class PlannerPlugin(ABC):
    """Turns a start and goal joint vector into timed waypoints."""

    def __init__(self, node, arm: ArmConfig):
        self.node = node
        self.arm = arm

    @abstractmethod
    def plan(self, start: List[float], goal: List[float]):
        """Returns (waypoints, times) or None on failure."""

    def shutdown(self):
        pass


class GripperPlugin(ABC):
    """Opens and closes the end effector."""

    def __init__(self, node, arm: ArmConfig):
        self.node = node
        self.arm = arm

    @abstractmethod
    def open(self) -> None:
        ...

    @abstractmethod
    def close(self) -> None:
        ...

    def shutdown(self):
        pass
