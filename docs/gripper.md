# Placeholder parallel gripper (`rb3_gripper`)

> **PLACEHOLDER. SIMULATION AND FAKE HARDWARE ONLY.** This is not a real product. The user has not yet given a gripper model, datasheet or control interface, so every number below was invented by the assistant to make a generic two-finger gripper simulable. Nothing here may be used on the real robot. Replace the description, limits, TCP and controller with the real gripper's data in Stage 8+.

Status labels: **TESTED** = run on 2026-11-06, output seen; **UNVERIFIED** = not checked.

## Tool selector (Stage 6b): two-finger, vacuum, marker

All tools are PLACEHOLDERS with invented geometry (simulation / fake hardware only). One tool is mounted at a time on the flange frame `tcp`. Select it with the `tool` argument (`none | two_finger | vacuum | marker`); the default `auto` keeps the old behaviour (`with_gripper:=true` means `two_finger`).

```bash
ros2 launch rb3_moveit_config demo.launch.py tool:=vacuum         # fake hardware + MoveIt
ros2 launch rb3_moveit_config sim_moveit.launch.py tool:=marker   # Gazebo + MoveIt
ros2 launch rb3_control fake.launch.py tool:=vacuum               # fake only
ros2 launch rb3_sim sim.launch.py tool:=marker                    # Gazebo only
```
`demo.launch.py`, `sim_moveit.launch.py` and `move_group.launch.py` default to `two_finger`. `rb3_mtc` still assumes `two_finger`.

| Tool | Frames | Geometry (invented) | Controller | MoveIt |
|------|--------|---------------------|------------|--------|
| `two_finger` | `gripper_tcp`, `tool_tcp` (same pose) | see below | `gripper_controller` | group `gripper`, end effector `hand`, arm tip `gripper_tcp` (unchanged) |
| `vacuum` | `vacuum_tcp`, `tool_tcp` (same pose) | 4-cup design after `docs/images/vacuum_gripper.png`: adapter disc r 0.04, plate 0.20 x 0.12 x 0.005, 4 fittings, 4 stems, 4 bellows cups (r 0.016) with lips (r 0.024) at x +-0.08, y +-0.045; TCP at the centre of the cup faces, 0.071 m from the flange. The vendor STEP `meshes/2_vacuum_gripper.STEP` (2-cup EPick) is not used (no converter) | none (rigid; suction comes in 6b-2) | group `vacuum` (links only), end effector `hand`, arm tip `tool_tcp` |
| `marker` | `marker_tcp`, `tool_tcp` (same pose) | pencil holder after `docs/images/drawing_gripper.png`: adapter disc, vertical bracket plate, clamp cylinder, pencil perpendicular to the tool axis so the tip points DOWN (world -z) at the home pose; TCP at the pen tip, 0.075 m along the tool axis and 0.136 m below it, tcp z axis down at home | none | group `marker` (links only), end effector `pen`, arm tip `tool_tcp` |
| `none` | `tcp` | - | none | arm tip `tcp` |

The tool axis (z of the tool base) is link6 `-y`, same as the gripper: at the zero pose the tool points along world `-y`.

Files: `rb3_gripper/urdf/{tool_select,vacuum_tool,marker_tool}.xacro`; MoveIt: `config/rb3_<tool>.srdf` (two-finger keeps `rb3.srdf`) and `config/moveit_controllers_arm_only.yaml` (vacuum, marker, none). The collision matrices for vacuum and marker were generated with `scripts/compute_collision_matrix.py --tool <name>` (10,000 samples, seed 1).

## Run
```bash
source /opt/ros/jazzy/setup.bash && cd ~/work_ros2/rb3_manipulation_ws
colcon build --packages-select rb3_gripper rb3_control rb3_sim rb3_moveit_config && source install/setup.bash
ros2 launch rb3_moveit_config demo.launch.py                      # fake hardware + gripper + MoveIt
ros2 launch rb3_moveit_config sim_moveit.launch.py                # Gazebo + gripper + MoveIt
ros2 launch rb3_sim sim.launch.py with_gripper:=true              # Gazebo only
ros2 launch rb3_control fake.launch.py with_gripper:=true         # fake only
# command it
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.035, max_effort: 10.0}}"   # close
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.0}}"                        # open
```
`with_gripper` defaults to `false` in `rb3_sim` and `rb3_control` (Stages 2-3 are unchanged) and is always `true` in `rb3_moveit_config`.

## Placeholder model (all invented)
| Item | Value |
|------|-------|
| Mount | `gripper_base` on the upstream `tcp` frame, assumed to be the flange face (**unverified**) |
| Frame | z = tool direction (link6 -y), y = finger opening direction (link6 z; vertical at the zero pose), x = link6 x |
| Palm | box 0.06 x 0.12 x 0.05 m, 0.4 kg |
| Fingers | boxes 0.02 x 0.01 x 0.06 m, 0.05 kg each, friction mu = 1.0 |
| Joints | `gripper_left_finger_joint` prismatic 0 (open) to 0.035 m (closed), effort 20 N, 0.1 m/s; `gripper_right_finger_joint` mimics the left (multiplier 1) |
| Opening | 0.09 m open, 0.02 m closed gap |
| `gripper_tcp` | grasp centre, 0.082 m from the flange along the tool axis (**estimated from the boxes, not measured**). At the zero pose it is at (0, -0.2894, 1.3692) |
| Meshes | none (primitive boxes) |

The arm's `tcp` (flange) frame is unchanged; `gripper_tcp` is a new frame. The MoveIt group `arm` now ends at `gripper_tcp`.

## Interfaces
| Item | Value |
|------|-------|
| Controller | `gripper_controller`, `position_controllers/GripperActionController` (Jazzy marks it deprecated in favour of `parallel_gripper_controller`, which uses a different action that MoveIt's simple controller manager does not support) |
| Action | `/gripper_controller/gripper_cmd` (`control_msgs/GripperCommand`), `position` = left-finger joint position in m |
| `max_effort` | **ignored** by this position controller; the force cap in Gazebo is the joint effort limit (20 N) |
| Stalling | `allow_stalling: true`: when the fingers stop on an object the goal ends with `stalled=true, reached_goal=false` (a grasp, not an error) |
| ros2_control | fake: `mock_components/GenericSystem` in a second `<ros2_control>` block; Gazebo: `GazeboSimSystem`. The right finger is a `mimic` joint (state only) |
| Config | `rb3_gripper/config/gripper_controller.yaml` (shared), `joint_limits.yaml` entries in `rb3_moveit_config` (0.1 m/s, 1.0 m/s^2 placeholders) |

MoveIt: group `gripper` (left finger joint), end effector `hand` (parent `tcp`, group `gripper`), named states `open` (0) and `closed` (0.035), `gripper_controller` of type `GripperCommand` in `moveit_controllers.yaml`.

## Gazebo physics engine changed to bullet-featherstone
Gazebo's default physics (DART) has no mimic-joint constraint: the left finger moved and the right one stayed at 0 (**TESTED**, log `Attempting to create a mimic constraint ... does not support mimic constraints`). `rb3_empty.sdf` and `rb3_pick_place.sdf` now load `gz-physics-bullet-featherstone-plugin` (installed with Gazebo). The Stage 2 and Stage 3 test suites were re-run on it and pass (**TESTED**: 2 launch tests in `rb3_sim`, 14 trajectory tests in `rb3_control`). Custom worlds must set the same engine when `with_gripper:=true`.

## Collision matrix
Re-generated with `compute_collision_matrix.py` (10,000 samples, seed 1; fingers sampled in 0 to 0.035): 20 pairs disabled (the 8 arm pairs plus `link6`-`gripper_base`, `gripper_base`-fingers as Adjacent, and gripper pairs that never collide with `link4`, `link5`, `link6` and with each other). Pairs such as `gripper_base`-`link3` (11.6%), `gripper_base`-`link0..2` (1.6 to 3.5%) and finger-`link0..3` (0.6 to 2.7%) stay enabled. At the zero pose the gripper is collision-free (**TESTED**).

## Tests (`rb3_moveit_config/test/`, simulation and fake hardware only)
| Test | Fake | Gazebo |
|------|------|--------|
| `gripper_controller` and `joint_trajectory_controller` active | pass | pass |
| `gripper_tcp` at zero pose via `/compute_fk` | (0.0000, -0.2894, 1.3692) | same |
| Close to 0.035 and open; right finger follows the left (mimic) | 0.0350 / 0.0350, back to 0 | 0.0349 / 0.0349, back to 0 |
| Partial width 0.02 | 0.0200 / 0.0200 | 0.0199 / 0.0199 |
| Command 0.06 (beyond the limit) | stays at 0.0350 | stays at 0.0350 |
| MoveIt plan and execute `closed` then `open` (group `gripper`) | 0.0343, 0.0009 | 0.0342, 0.0010 |
| Close on a 5 cm, 0.1 kg cube (mu 1.0): fingers stop at 0.020 | n/a | pass |
| Hold after removing the support: cube z change | n/a | < 0.1 mm |
| Move the arm (0.217 m): cube-to-`gripper_tcp` distance | n/a | 0.0 to 1 mm |
| Release: cube falls onto the open lower finger | n/a | dropped 0.020 m |

The Stage 4 arm tests also pass with the gripper attached (**TESTED**). Not covered: speed, force or slip limits, a grasp while the arm accelerates hard, grasping from a table.

## Known limitations
- Everything is invented; `gripper_tcp` is an estimate and the flange assumption is unverified. Pick accuracy at Stage 10 depends on the real values.
- The finger gap is vertical at the zero pose, so a cube lying on a table is approached from the side only by re-orienting the wrist (Stage 5/10 topic). The mounting rotation is a placeholder choice.
- In the grasp test the cube sits on two thin posts and is held by friction after they are removed; grasping from a real table is **UNVERIFIED**.
- Gripping force is only the 20 N joint effort cap in Gazebo; the fake controller has no force model. The real gripper's force/width semantics are unknown.
- Closing from 0.035 reported `reached_goal=False, stalled=True` on fake hardware (it stops at the limit); callers should accept `stalled`.
- The Stage 5 kinematics/planning stage was skipped by request; IK success and Cartesian paths are still **UNVERIFIED**.
- No hardware control path exists; it must be designed for the real gripper in Stage 8.

## Vacuum suction (Stage 6b-2, simulation only)
`tool:=vacuum` with the pick-and-place world (`world:=rb3_pick_place.sdf`) starts `rb3_sim/scripts/vacuum_node.py`:
- Service `/vacuum/set_suction` (`std_srvs/SetBool`). `true`: succeeds only if a cube face is within 15 mm of `vacuum_tcp` and faces the cups within 15 deg; otherwise it fails with the distance in the message and nothing moves. `false`: releases the held cube (succeeds also when nothing is held).
- Topics `/vacuum/suction` (`Bool`) and `/vacuum/attached` (`String`, cube name or empty), latched.
- How it works: one Gazebo `DetachableJoint` plugin per cube in `rb3_1200e_sim.urdf.xacro` (parent `link6`, because fixed joints are lumped), driven through gz-transport (cube poses come from `/world/<name>/pose/info`; `ros_gz_bridge` drops the names, so the node uses the gz Python API). The plugin attaches its joint at start-up, so the node first detaches all cubes and only then accepts suction.
- Limits (PLACEHOLDER): this is an idealisation, not a vacuum model. There is no pressure, leak, payload limit or suction delay. The four cups sit at x +-0.08, y +-0.045 m, wider than the 5 cm test cubes, so physically no cup touches the cube; the 15 mm rule is measured at the tool centre and the cube then hangs rigidly below the plate. Use bigger objects or fewer / closer cups before treating this as realistic.
- Example: `ros2 launch rb3_moveit_config sim_moveit.launch.py tool:=vacuum world:=rb3_pick_place.sdf`, then `ros2 service call /vacuum/set_suction std_srvs/srv/SetBool "{data: true}"` with the tool above a cube.
- Several simulations on one machine share Gazebo's transport: give each its own `GZ_PARTITION` (and `ROS_DOMAIN_ID`).
