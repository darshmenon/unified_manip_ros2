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

## Supported arms

Headless 1920x1080 renders at each arm's home pose (`python3 tools/render_arm.py`). All 17 arm configs here (OpenArm counts as two) pass the launch check, the MoveIt planning check and a full pick and place in the fake simulator. OpenArm is the exception for Gazebo and perception: it hangs from a column with a rotated base frame, so its Gazebo scene and camera-driven picking are not done yet. Click an image for full size.

### Universal Robots

<table>
<tr>
<td align="center" width="25%"><a href="docs/images/ur3.png"><img src="docs/images/ur3.png" width="100%"></a><br><b>UR3</b><br><sub><code>arm:=ur3</code></sub></td>
<td align="center" width="25%"><a href="docs/images/ur5e.png"><img src="docs/images/ur5e.png" width="100%"></a><br><b>UR5e</b><br><sub><code>arm:=ur5e</code></sub></td>
<td align="center" width="25%"><a href="docs/images/ur10.png"><img src="docs/images/ur10.png" width="100%"></a><br><b>UR10</b><br><sub><code>arm:=ur10</code></sub></td>
<td align="center" width="25%"><a href="docs/images/ur10e.png"><img src="docs/images/ur10e.png" width="100%"></a><br><b>UR10e</b><br><sub><code>arm:=ur10e</code></sub></td>
</tr>
</table>

### Franka Emika

<table>
<tr>
<td align="center" width="50%"><a href="docs/images/franka.png"><img src="docs/images/franka.png" width="100%"></a><br><b>FR3</b><br><sub><code>arm:=franka</code></sub></td>
<td align="center" width="50%"><a href="docs/images/panda.png"><img src="docs/images/panda.png" width="100%"></a><br><b>Panda</b><br><sub><code>arm:=panda</code></sub></td>
</tr>
</table>

### UFACTORY xArm

<table>
<tr>
<td align="center" width="33%"><a href="docs/images/xarm5.png"><img src="docs/images/xarm5.png" width="100%"></a><br><b>xArm5</b><br><sub><code>arm:=xarm5</code></sub></td>
<td align="center" width="33%"><a href="docs/images/xarm6.png"><img src="docs/images/xarm6.png" width="100%"></a><br><b>xArm6</b><br><sub><code>arm:=xarm6</code></sub></td>
<td align="center" width="33%"><a href="docs/images/xarm7.png"><img src="docs/images/xarm7.png" width="100%"></a><br><b>xArm7</b><br><sub><code>arm:=xarm7</code></sub></td>
</tr>
</table>

### Kinova

<table>
<tr>
<td align="center" width="33%"><a href="docs/images/kinova_gen3.png"><img src="docs/images/kinova_gen3.png" width="100%"></a><br><b>Gen3</b><br><sub><code>arm:=kinova_gen3</code></sub></td>
<td align="center" width="33%"><a href="docs/images/kinova_gen3_lite.png"><img src="docs/images/kinova_gen3_lite.png" width="100%"></a><br><b>Gen3 Lite</b><br><sub><code>arm:=kinova_gen3_lite</code></sub></td>
<td align="center" width="33%"><a href="docs/images/jaco2_6dof.png"><img src="docs/images/jaco2_6dof.png" width="100%"></a><br><b>Jaco2</b><br><sub><code>arm:=jaco2_6dof</code></sub></td>
</tr>
</table>

### KUKA

<table>
<tr>
<td align="center" width="50%"><a href="docs/images/kuka_iiwa7.png"><img src="docs/images/kuka_iiwa7.png" width="100%"></a><br><b>iiwa7</b><br><sub><code>arm:=kuka_iiwa7</code></sub></td>
<td align="center" width="50%"><a href="docs/images/kuka_iiwa14.png"><img src="docs/images/kuka_iiwa14.png" width="100%"></a><br><b>iiwa14</b><br><sub><code>arm:=kuka_iiwa14</code></sub></td>
</tr>
</table>

### OpenArm (two arms on one column)

<table>
<tr>
<td align="center" width="100%"><a href="docs/images/openarm_left.png"><img src="docs/images/openarm_left.png" width="100%"></a><br><b>openarm_left / openarm_right</b><br><sub><code>arm:=openarm_left</code></sub></td>
</tr>
</table>

### Fanuc

<table>
<tr>
<td align="center" width="100%"><a href="docs/images/fanuc_m710ic.png"><img src="docs/images/fanuc_m710ic.png" width="100%"></a><br><b>M-710iC</b><br><sub><code>arm:=fanuc_m710ic</code></sub></td>
</tr>
</table>

## Gazebo: camera, moving arm and pick and place

Everything runs headless (no display). `gazebo_camera.launch.py` builds a Gazebo world for the chosen arm (table, a red box, a blue cylinder, an overhead RGB-D camera, and the arm itself at its home pose), bridges the camera to ROS 2, and `gazebo_sync` copies `/joint_states` onto the arm so it moves in Gazebo.

    ros2 launch unified_manip gazebo_camera.launch.py arm:=franka                 # headless; headless:=false for the Gazebo window
    ros2 launch unified_manip pick_place.launch.py arm:=franka cloud_topic:=/camera/points
    ros2 topic pub --once /pick_place/pick_first std_msgs/msg/Empty "{}"          # detect the box from the depth camera, pick it, place it

Topics from Gazebo: `/camera/points` (PointCloud2), `/camera/image`, `/camera/depth_image`, `/overview` (1920x1080). Make pictures and GIFs:

    python3 tools/gazebo_arm_images.py [arm]        # docs/images/gazebo/<arm>.png
    python3 tools/make_pick_place_gif.py <arm>      # docs/gifs/<arm>_pick_place.gif

<table>
<tr>
<td align="center" width="50%"><img src="docs/gifs/franka_pick_place.gif" width="100%"><br><b>Franka FR3</b></td>
<td align="center" width="50%"><img src="docs/gifs/panda_pick_place.gif" width="100%"><br><b>Franka Panda</b> (working finger gripper)</td>
</tr>
<tr>
<td align="center" width="50%"><img src="docs/gifs/ur5e_pick_place.gif" width="100%"><br><b>UR5e</b></td>
<td align="center" width="50%"><img src="docs/gifs/xarm6_pick_place.gif" width="100%"><br><b>xArm6</b></td>
</tr>
</table>

What is real and what is not: the cloud, the perception, MoveIt planning and the motion sequence are real. The arm in Gazebo is a kinematic mirror of the fake joint state simulator, with no physics and no `ros2_control`, and the box is carried by pinning its pose to the tool between the grasp and place steps. Only the Panda has a gripper that opens and closes; the other arms use the `none` gripper, which only logs.

<details>
<summary>Gazebo pictures of all arms (except OpenArm)</summary>

**Universal Robots**

<table>
<tr>
<td align="center" width="25%"><a href="docs/images/gazebo/ur3.png"><img src="docs/images/gazebo/ur3.png" width="100%"></a><br><sub>UR3</sub></td>
<td align="center" width="25%"><a href="docs/images/gazebo/ur5e.png"><img src="docs/images/gazebo/ur5e.png" width="100%"></a><br><sub>UR5e</sub></td>
<td align="center" width="25%"><a href="docs/images/gazebo/ur10.png"><img src="docs/images/gazebo/ur10.png" width="100%"></a><br><sub>UR10</sub></td>
<td align="center" width="25%"><a href="docs/images/gazebo/ur10e.png"><img src="docs/images/gazebo/ur10e.png" width="100%"></a><br><sub>UR10e</sub></td>
</tr>
</table>

**Franka Emika**

<table>
<tr>
<td align="center" width="50%"><a href="docs/images/gazebo/franka.png"><img src="docs/images/gazebo/franka.png" width="100%"></a><br><sub>FR3</sub></td>
<td align="center" width="50%"><a href="docs/images/gazebo/panda.png"><img src="docs/images/gazebo/panda.png" width="100%"></a><br><sub>Panda</sub></td>
</tr>
</table>

**UFACTORY xArm**

<table>
<tr>
<td align="center" width="33%"><a href="docs/images/gazebo/xarm5.png"><img src="docs/images/gazebo/xarm5.png" width="100%"></a><br><sub>xArm5</sub></td>
<td align="center" width="33%"><a href="docs/images/gazebo/xarm6.png"><img src="docs/images/gazebo/xarm6.png" width="100%"></a><br><sub>xArm6</sub></td>
<td align="center" width="33%"><a href="docs/images/gazebo/xarm7.png"><img src="docs/images/gazebo/xarm7.png" width="100%"></a><br><sub>xArm7</sub></td>
</tr>
</table>

**Kinova**

<table>
<tr>
<td align="center" width="33%"><a href="docs/images/gazebo/kinova_gen3.png"><img src="docs/images/gazebo/kinova_gen3.png" width="100%"></a><br><sub>Gen3</sub></td>
<td align="center" width="33%"><a href="docs/images/gazebo/kinova_gen3_lite.png"><img src="docs/images/gazebo/kinova_gen3_lite.png" width="100%"></a><br><sub>Gen3 Lite</sub></td>
<td align="center" width="33%"><a href="docs/images/gazebo/jaco2_6dof.png"><img src="docs/images/gazebo/jaco2_6dof.png" width="100%"></a><br><sub>Jaco2</sub></td>
</tr>
</table>

**KUKA**

<table>
<tr>
<td align="center" width="50%"><a href="docs/images/gazebo/kuka_iiwa7.png"><img src="docs/images/gazebo/kuka_iiwa7.png" width="100%"></a><br><sub>iiwa7</sub></td>
<td align="center" width="50%"><a href="docs/images/gazebo/kuka_iiwa14.png"><img src="docs/images/gazebo/kuka_iiwa14.png" width="100%"></a><br><sub>iiwa14</sub></td>
</tr>
</table>

**Fanuc**

<table>
<tr>
<td align="center" width="100%"><a href="docs/images/gazebo/fanuc_m710ic.png"><img src="docs/images/gazebo/fanuc_m710ic.png" width="100%"></a><br><sub>M-710iC</sub></td>
</tr>
</table>

</details>

## Launch commands

Every arm with a URDF launches the same way. `moveit.launch.py` starts `move_group`, `robot_state_publisher`, the manager (MoveIt planner) and a fake joint state publisher that also follows trajectory commands, so nothing else is needed to try it. Add `rviz:=true` for RViz, and `fake_joint_states:=false` when a simulator or real arm publishes `/joint_states`.

| arm | MoveIt | MoveIt + perception + pick and place |
|---|---|---|
| ur3 | `ros2 launch unified_manip moveit.launch.py arm:=ur3` | `ros2 launch unified_manip pick_place.launch.py arm:=ur3` |
| ur5e | `ros2 launch unified_manip moveit.launch.py arm:=ur5e` | `ros2 launch unified_manip pick_place.launch.py arm:=ur5e` |
| ur10 | `ros2 launch unified_manip moveit.launch.py arm:=ur10` | `ros2 launch unified_manip pick_place.launch.py arm:=ur10` |
| ur10e | `ros2 launch unified_manip moveit.launch.py arm:=ur10e` | `ros2 launch unified_manip pick_place.launch.py arm:=ur10e` |
| franka | `ros2 launch unified_manip moveit.launch.py arm:=franka` | `ros2 launch unified_manip pick_place.launch.py arm:=franka` |
| panda | `ros2 launch unified_manip moveit.launch.py arm:=panda` | `ros2 launch unified_manip pick_place.launch.py arm:=panda` |
| xarm5 | `ros2 launch unified_manip moveit.launch.py arm:=xarm5` | `ros2 launch unified_manip pick_place.launch.py arm:=xarm5` |
| xarm6 | `ros2 launch unified_manip moveit.launch.py arm:=xarm6` | `ros2 launch unified_manip pick_place.launch.py arm:=xarm6` |
| xarm7 | `ros2 launch unified_manip moveit.launch.py arm:=xarm7` | `ros2 launch unified_manip pick_place.launch.py arm:=xarm7` |
| fanuc_m710ic | `ros2 launch unified_manip moveit.launch.py arm:=fanuc_m710ic` | `ros2 launch unified_manip pick_place.launch.py arm:=fanuc_m710ic` |
| kinova_gen3 | `ros2 launch unified_manip moveit.launch.py arm:=kinova_gen3` | `ros2 launch unified_manip pick_place.launch.py arm:=kinova_gen3` |
| kinova_gen3_lite | `ros2 launch unified_manip moveit.launch.py arm:=kinova_gen3_lite` | `ros2 launch unified_manip pick_place.launch.py arm:=kinova_gen3_lite` |
| kuka_iiwa7 | `ros2 launch unified_manip moveit.launch.py arm:=kuka_iiwa7` | `ros2 launch unified_manip pick_place.launch.py arm:=kuka_iiwa7` |
| kuka_iiwa14 | `ros2 launch unified_manip moveit.launch.py arm:=kuka_iiwa14` | `ros2 launch unified_manip pick_place.launch.py arm:=kuka_iiwa14` |
| jaco2_6dof | `ros2 launch unified_manip moveit.launch.py arm:=jaco2_6dof` | `ros2 launch unified_manip pick_place.launch.py arm:=jaco2_6dof` |
| openarm_left | `ros2 launch unified_manip moveit.launch.py arm:=openarm_left` | `ros2 launch unified_manip pick_place.launch.py arm:=openarm_left` |
| openarm_right | `ros2 launch unified_manip moveit.launch.py arm:=openarm_right` | `ros2 launch unified_manip pick_place.launch.py arm:=openarm_right` |

`pick_place.launch.py` runs perception on `/camera/depth/color/points` by default; add `cloud_topic:=/camera/points` for the Gazebo camera. On OpenArm, MoveIt and pick and place work in the fake simulator, but the perception crop assumes a z-up base frame, so camera-driven picking is not supported for it yet.

    source install/setup.bash
    ros2 topic pub --once /manip_manager/goal std_msgs/msg/Float64MultiArray "{data: [0.3, -0.6, 0.0, -2.2, 0.0, 1.571, 0.785]}"   # joint goal through MoveIt

## Perception and pick and place

`perception` turns any `PointCloud2` into object poses in the arm's base frame: crop, voxel downsample, RANSAC table removal, Euclidean clustering, then a top-down grasp pose per object (xy centroid, top height, yaw from the principal axis). It needs only numpy and scipy and works for every arm, because the base frame and grasp orientation come from the arm YAML.

`pick_place` runs: open, pre-grasp, grasp, close, lift, pre-place, place, open, retreat. Each move is a MoveIt pose goal on the arm's `tip_link`, executed by the arm's controller plugin. The gripper is a third plugin type, set per arm in its YAML:

    gripper: {plugin: gripper_action, action: /gripper_controller/gripper_cmd, open: 0.04, closed: 0.0, tcp_offset: 0.1}
    gripper: {plugin: joint_position, topic: /gripper/commands, open: [0.04], closed: [0.0]}
    # no gripper key = plugin "none": the steps run and the gripper calls are only logged

    ros2 topic pub --once /pick_place/pick_first std_msgs/msg/Empty "{}"        # pick the top-most detected object
    ros2 topic pub --once /pick_place/goal geometry_msgs/msg/PoseArray "{...}"  # poses[0] = pick, poses[1] = place

Without a camera: `python3 tools/fake_cloud.py --frame <arm base_link> --box 0.45 0 0.05` publishes a table and a box.

Checks (all run headless): `python3 tools/render_arm.py [arm]` (HD image), `python3 tools/find_home.py <arm>` (searches for a good tool-down ready pose), `python3 tools/check_moveit.py [arm]` (MoveIt plans for each arm) and `python3 tools/check_pick_place.py <arm>` (full pick and place in the fake simulator).

## Descriptions

`unified_manip_description` ships URDF, SRDF and meshes for every arm: ur3, ur5e, ur10, ur10e, franka (FR3), panda, xarm5, xarm6, xarm7, fanuc_m710ic, kinova_gen3, kinova_gen3_lite, jaco2_6dof, kuka_iiwa7, kuka_iiwa14 and openarm (both arms in one URDF; its visual meshes are decimated, see `tools/import_openarm.py`). Licenses are in `unified_manip_description/LICENSES.md`.
