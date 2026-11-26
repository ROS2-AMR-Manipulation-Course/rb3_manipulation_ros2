# RB3-1200 robot description (`rb3_1200e`)

Source: `src/rbpodo_ros2/rbpodo_description` (upstream, unmodified, commit `5e8294a`).
Model file: `robots/rb3_1200e.urdf.xacro` (includes `rb_6dof.xacro`, `robots/rb3_1200e/{joint,link}.yaml`).
Status labels: **TESTED** = command run and output seen on 2026-11-06. **UNVERIFIED** = not checked against manufacturer documentation or hardware.

## Variant choice
The repo has two RB3-1200 variants with different geometry. This project uses **`rb3_1200e`** (chosen by the user). See "Differences from `rb3_1200e_u`" below. Whether `rb3_1200e` matches the physical unit is **UNVERIFIED**.

## Kinematic chain
```mermaid
flowchart LR
  link0 -- base (z) --> link1 -- shoulder (y) --> link2 -- elbow (y) --> link3 -- wrist1 (y) --> link4 -- wrist2 (z) --> link5 -- wrist3 (y) --> link6 -- tcp_joint (fixed) --> tcp
```

| Joint | Type | Parent -> Child | Origin xyz (m) | Axis | Limits (rad) | Velocity | Effort |
|-------|------|-----------------|----------------|------|--------------|----------|--------|
| base | revolute | link0 -> link1 | 0 0 0.1692 | z | -3.14 .. 3.14 | 3.14 | 10 |
| shoulder | revolute | link1 -> link2 | 0 0 0 | y | -3.14 .. 3.14 | 3.14 | 10 |
| elbow | revolute | link2 -> link3 | 0 -0.1484 0.5669 | y | -3.14 .. 3.14 | 3.14 | 10 |
| wrist1 | revolute | link3 -> link4 | 0 0.1484 0.5224 | y | -3.14 .. 3.14 | 3.14 | 10 |
| wrist2 | revolute | link4 -> link5 | 0 -0.1107 0 | z | -3.14 .. 3.14 | 3.14 | 10 |
| wrist3 | revolute | link5 -> link6 | 0 0 0.1107 | y | -3.14 .. 3.14 | 3.14 | 10 |
| tcp_joint | fixed | link6 -> tcp | 0 -0.0967 0 | - | - | - | - |

All origins have rpy = 0. Source of every value: `robots/rb3_1200e/joint.yaml` and the xacro; the generated URDF matches the committed `robots/rb3_1200e.urdf` (links, joints, origins, axes, limits, masses, mesh paths).

**Limits are UNVERIFIED.** Every joint is +-3.14 rad with velocity 3.14 and effort 10, which looks generic. Do not use them for hardware until checked against the RB3-1200 manual. The `tcp` offset (`0 -0.0967 0`) is also UNVERIFIED and will change when the gripper is added (Stage 6).

## TF at the zero pose (all joints 0)
With all rotations identity, `tcp` is the sum of the origins:
x = 0; y = -0.1484 + 0.1484 - 0.1107 - 0.0967 = -0.2074; z = 0.1692 + 0.5669 + 0.5224 + 0.1107 = 1.3692.
Measured with `tf2_echo link0 tcp`: translation `[0.000, -0.207, 1.369]`, identity rotation. **TESTED**, matches.

## Links, meshes, inertia
- Visual: `meshes/rb3_1200e/visual/link{0..6}.dae` (COLLADA, meters). Collision: `meshes/rb3_1200e/collision/link{0..6}.stl` (binary STL). All 14 `package://` references resolve. **TESTED**
- Collision mesh sizes (triangles): link0 16071, link1 8411, link2 20260, link3 21567, link4 12244, link5 12248, link6 9923; total about 100.7k. These are fine-grained for collision checking and may slow MoveIt planning; consider simplified collision meshes in Stage 4/5 (decision for the user).
- Inertials: links 1-6 have mass (4.09, 9.64, 4.00, 1.51, 1.51, 0.21 kg; total 20.95 kg) and positive-definite inertia tensors that satisfy the triangle inequality. **TESTED** (numeric check). `link0` and `tcp` have no inertial (fine for a fixed base; Stage 2 must fix the base to the world).
- Upstream note (`robots/rb3_1200e/README.md`, Korean): the base-to-second-axis distance is labelled 0.1655 m but the model uses 0.1692 m, marked "to be fixed". Not changed here. **Open question: which value is correct for the physical robot.**

## Differences from `rb3_1200e_u`
Same joint names, axes, limits, TCP offset and base height. Different: elbow, wrist1, wrist2, wrist3 origins (`rb3_1200e` has a +-0.1484 m lateral offset between shoulder and elbow; `_u` does not), link masses, centers of mass and inertias, and every mesh file.

## Verification commands
```bash
# use a shell with only ROS Jazzy sourced (no other workspace overlays)
source /opt/ros/jazzy/setup.bash
cd ~/work_ros2/rb3_manipulation_ws
colcon build --packages-select rbpodo_description && source install/setup.bash
xacro install/rbpodo_description/share/rbpodo_description/robots/rb3_1200e.urdf.xacro use_fake_hardware:=true > /tmp/rb3_1200e.urdf
check_urdf /tmp/rb3_1200e.urdf          # expect: Successfully Parsed XML, root link0 ... tcp
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(cat /tmp/rb3_1200e.urdf)" &
ros2 run joint_state_publisher joint_state_publisher --ros-args -p robot_description:="$(cat /tmp/rb3_1200e.urdf)" &
ros2 run tf2_ros tf2_echo link0 tcp     # expect translation [0.000, -0.207, 1.369]
```

## Display the robot (launch file)
Package `rb3_description` (new, visualization only: no ros2_control, no hardware driver; upstream untouched).
```bash
source /opt/ros/jazzy/setup.bash          # clean shell: no other workspaces
cd ~/work_ros2/rb3_manipulation_ws
colcon build --packages-select rbpodo_description rb3_description
source install/setup.bash
ros2 launch rb3_description display.launch.py
```
Arguments: `model_id:=rb3_1200e` (default; `rb3_1200e_u` also works), `gui:=true|false` (joint sliders or fixed zero pose), `rviz:=true|false`, `rviz_config:=<file>`.
Starts `robot_state_publisher`, `joint_state_publisher_gui` (or the non-GUI one) and RViz (Fixed Frame `link0`, RobotModel, TF, Grid).

Tested 2026-11-06: headless run (`gui:=false rviz:=false`) starts both nodes and `tf2_echo link0 tcp` gives `[0.000, -0.207, 1.369]`; RViz starts and loads the config without errors; the slider GUI starts. **TESTED**. What it looks like (meshes, joint directions, zero pose) is **UNVERIFIED** until you check:
- all 7 links show meshes, no white or missing parts;
- each slider (`base`, `shoulder`, `elbow`, `wrist1`, `wrist2`, `wrist3`) moves the expected joint in the expected direction;
- at the zero pose the `tcp` frame is about 1.37 m up and 0.21 m to the side (-y);
- optional: in RobotModel disable Visual and enable Collision to view the collision meshes.

## Troubleshooting
| Symptom | Cause | Fix |
|---------|-------|-----|
| `package 'rbpodo_description' not found` from xacro | package not built or workspace not sourced | `colcon build --packages-select rbpodo_description && source install/setup.bash` |
| Package lookups search unrelated workspaces | other workspaces sourced in the shell | open a new shell and source only `/opt/ros/jazzy` and this workspace |
| Upstream `rbpodo_description display.launch.py` fails on `urdf_launch` | `ros-jazzy-urdf-launch` not installed | use `rb3_description display.launch.py` |
| RViz: "no Qt platform plugin could be initialized" | shell lacks display variables (`DISPLAY`/`WAYLAND_DISPLAY`/`XAUTHORITY`) | run from a normal desktop terminal |
| RobotModel shows red / no transform | `robot_state_publisher` not running | check the launch output |
| `tf2_echo` says frame `link0` does not exist | started before the publishers | wait a few seconds and retry |
