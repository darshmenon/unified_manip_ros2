"""Pick-and-place as a list of steps, independent of the arm. Pure functions so it is unit-testable."""
from dataclasses import dataclass
from typing import List, Optional, Sequence


@dataclass
class Step:
    name: str
    position: Optional[Sequence[float]] = None   # tool-tip pose in the arm base frame, None for gripper-only steps
    quaternion: Optional[Sequence[float]] = None
    gripper: Optional[str] = None                # 'open' | 'close' after reaching the pose


def pick_place_steps(pick, pick_q, place, place_q, approach=0.12, grasp_depth=0.02, lift=0.12, tcp_offset=0.0):
    """pick/place: [x y z] of the object's top surface and where its top should end up.
    The tool frame sits tcp_offset above the fingertips; the fingers close grasp_depth below the top."""
    def at(p, dz):
        return [p[0], p[1], p[2] + dz]
    g = tcp_offset - grasp_depth
    return [
        Step('open', gripper='open'),
        Step('pre_grasp', at(pick, g + approach), pick_q),
        Step('grasp', at(pick, g), pick_q, gripper='close'),
        Step('lift', at(pick, g + lift), pick_q),
        Step('pre_place', at(place, g + approach + lift * 0), place_q),
        Step('place', at(place, g + 0.005), place_q, gripper='open'),
        Step('retreat', at(place, g + approach), place_q),
    ]
