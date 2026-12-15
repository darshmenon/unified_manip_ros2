# unified_manip_ros2

![architecture](docs/architecture.svg)

One ROS 2 manipulation node for any arm. Pick the arm from a YAML, swap controller and planner plugins at launch or at runtime.

    ros2 launch unified_manip manip.launch.py arm:=franka controller:=joint_trajectory planner:=moveit
    ros2 param set /manip_manager controller joint_position      # swap live
    ros2 topic pub --once /manip_manager/go_home std_msgs/msg/Empty "{}"
    ros2 topic pub --once /manip_manager/goal std_msgs/msg/Float64MultiArray "{data: [...]}"

| | built-in |
|---|---|
| arms (`config/arms/*.yaml`) | ur3, ur5e, ur10, ur10e, franka (fr3), panda, xarm5, xarm6, xarm7, kinova_gen3, kinova_gen3_lite, jaco2_6dof, kuka_iiwa7, kuka_iiwa14, openarm_left, openarm_right, fanuc_m710ic (only ur3, franka, xarm6 checked against your configs; the rest use the vendor's usual joint names and default topics, so check them) |
| controllers | `joint_trajectory`, `joint_position` |
| planners | `linear`, `moveit` |

Add an arm: drop a YAML in `config/arms/`. Add a plugin: subclass `ControllerPlugin` or `PlannerPlugin` in `base.py` and pass `my_pkg.module:Class` as the name, or register it in `registry.py`.

## Descriptions

`unified_manip_description` ships URDF, SRDF and meshes for ur3, ur5e, ur10, ur10e, franka (FR3), panda, xarm5, xarm6, xarm7, fanuc_m710ic, kinova_gen3, kinova_gen3_lite, kuka_iiwa7 and kuka_iiwa14. Jaco2 and OpenArm have joint and topic configs only, with no URDF yet. Licenses are in `unified_manip_description/LICENSES.md`.
