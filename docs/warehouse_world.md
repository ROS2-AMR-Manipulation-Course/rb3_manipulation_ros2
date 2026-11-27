# Warehouse package-sorting cell (Gazebo Harmonic, in `rb3_sim`) - SIMULATION ONLY

The world itself has no MoveIt, classification or conveyor tracking. The input conveyor can be started and stopped (it starts stopped). The RB3-1200E or RB3-1200E_U stands on a pedestal;
software suction is optional (`suction:=true`). These files were the `rb3_warehouse` package before it was merged into `rb3_sim`.

## Run
```bash
source /opt/ros/jazzy/setup.bash
cd ~/work_ros2/rb3_manipulation_ws
colcon build --packages-up-to rb3_sim && source install/setup.bash
ros2 launch rb3_sim warehouse.launch.py                               # RB3-1200E, Gazebo GUI
ros2 launch rb3_sim warehouse.launch.py model_id:=rb3_1200e_u        # RB3-1200E_U
ros2 launch rb3_sim warehouse.launch.py headless:=true                # server only
```
Arguments: `model_id` (`rb3_1200e` | `rb3_1200e_u`), `headless`, `tool` (`vacuum` placeholder | `none`), `camera` (bridge the overhead
camera), `suction` (`false` | `true`), `suction_objects`, `world` (another SDF, full path).
This launch is short for `ros2 launch rb3_sim sim.launch.py world:=warehouse`. Run one simulation at a time (or use separate `GZ_PARTITION` / `ROS_DOMAIN_ID`).
Camera topics: `/camera/color/image_raw`, `/camera/color/camera_info`, `/camera/aligned_depth_to_color/image_raw`,
`/camera/depth/color/points_gz` (same names as `rb3_vision`; TF `link0 -> camera_link -> camera_color_optical_frame`).

## Conveyor belt
```bash
ros2 service call /conveyor/set_running std_srvs/srv/SetBool "{data: true}"     # start (0.15 m/s toward +x)
ros2 service call /conveyor/set_running std_srvs/srv/SetBool "{data: false}"    # stop
```
`scripts/conveyor_node.py` (started with this world) publishes the roller speed on the Gazebo topic `/conveyor/cmd_vel` and `/conveyor/running`; parameter `speed` (m/s, at most 0.5). Simulation only.

- The belt runs only while the cell's software stop says "ok" ([vacuum_mtc.md](vacuum_mtc.md#software-stop-for-the-cell-simulation-only)); it is not an emergency stop.
- **The end is open:** packages that reach x = +0.70 m fall off. Nothing stops the belt automatically yet.
- Each command-line `ros2 service call` takes a while, so timing the belt that way moves packages much farther than the intended time suggests.
- MoveIt still sees the belt as one solid slab (`warehouse_scene.yaml`, unchanged). Package positions in that yaml are the **start** positions: after the belt has moved, `vacuum_mtc` needs the new positions (`overrides:=`). Give each height **2 mm above the resting height**; at exact contact MoveIt reports a collision with the belt (`conveyor_0 colliding`).
- Roller length matters: with 0.49 m the rollers rubbed on the guide rails and the belt ran at 0.04 to 0.06 m/s.

| Check (**TESTED**, Gazebo) | Result |
|---|---|
| `test_warehouse_belt`: belt stopped at start | packages move under 2 mm in 5 s |
| small, medium and large, straight and turned 20 deg; 4 passing runs, 24 rides | 0.149 to 0.150 m/s; sideways at most 0.9 mm, height 0.7 mm, turn 1.1 deg |
| stop and restart | creep at most 0.1 mm in 4 s; moves again after restart |
| `vacuum_mtc pick_place_all`, belt never started (1 run) | 4 of 4 placed, 3 to 4 mm from the slots (x, y) |
| same after the belt moved all packages 90 mm and stopped, true positions + 2 mm passed as overrides (1 run) | 3 of 3 attempted before the 4th were placed (within 1 mm); `pkg_s2` at x = 0.613 had no grasp plan |
| plan-only reach check for that small package at y = 0.70 (fake hardware, 3 tries each) | plan found at x = 0.52 and 0.56, not at 0.59 or 0.613 |

**Not tested:** other speeds, packages close together or touching while moving, the arm near a moving belt, `rb3_1200e_u` with the new belt.

## Layout (world frame: floor z = 0, robot base axis at the origin, +y toward the conveyor, +x to the right of the robot)
| Item | Position / size | Source |
|---|---|---|
| Robot pedestal | 0.40 x 0.40 m, top z = 0.20 m, robot base (link0) on top | placeholder size |
| Input conveyor | 1.4 (x) x 0.5 (y) m, belt top z = 0.75 m, centre (0, 0.70); 28 driven rollers (r 0.02, pitch 0.05, length 0.45 m), **starts stopped**, guide rails (inner width 0.46 m), pick-zone limit marks on the side frames | size from brief |
| Zone A small / B medium / C large / D reject | tables 0.50 x 0.50 m, top z = 0.40 m, bin rim 0.55 m, on an arc of radius 0.95 m around the robot at (-0.918,-0.246), (-0.545,-0.778), (0.545,-0.778), (0.918,-0.246); green, blue, yellow, red; letter signs on the fence at x = -0.87, -0.29, 0.29, 0.87 | zones from brief; arc chosen because tool-down placing into the first straight-row layout (A and D at 1.09 m) was out of reach (see [vacuum_mtc.md](vacuum_mtc.md)) |
| Overhead RGB-D camera | gantry (posts at x = ±1.0, y = 1.25), camera at (0, 0.70, 1.95), looking straight down, 1.2 m above the belt; D435i spec of `rb3_vision` | height from brief |
| Safety fence | x -1.6..1.6, y -1.25..1.55, 1.8 m high, translucent mesh panels with collision, gate opening on the +x side (y 0..1.2) | placeholder |
| Lighting | 4 hanging lamps at z = 3.0 m (spot lights, no shadows) on 4 columns + a weak directional light with shadows | placeholder |
| Floor | 6 x 6 m concrete slab (generated texture), yellow floor markings around the fence | |
| Packages | small 0.15^3, medium 0.25x0.20x0.20, large 0.35x0.25x0.25 m (brief); 4 on the belt (S, M, L, S) + 3 on an infeed pallet at x = -1.15; masses 0.20 / 0.35 / 0.50 kg, friction 0.7 (**invented**) | sizes from brief |

## Vacuum suction in this world (for MTC / MoveIt)
`ros2 launch rb3_sim warehouse.launch.py suction:=true [model_id:=rb3_1200e_u]` starts the world + robot with the placeholder vacuum tool + `vacuum_node.py`
(`/vacuum/set_suction`, std_srvs/SetBool; attaches one of `pkg_s1, pkg_m1, pkg_l1, pkg_s2` when the cup faces are within 15 mm and 15 degrees of a top face). `urdf/rb3_1200e_sim.urdf.xacro`
adds one Gazebo DetachableJoint per name in `suction_objects`. `config/warehouse_scene.yaml` (generated) holds the package sizes and the MoveIt scene. Motion and planning: [vacuum_mtc.md](vacuum_mtc.md).

## Files
Paths below are relative to `src/rb3_sim`. `worlds/warehouse_sorting.sdf` is **generated**: edit `scripts/make_warehouse_world.py`, then
`python3 scripts/make_warehouse_world.py > worlds/warehouse_sorting.sdf`. `scripts/make_textures.py` regenerates the textures.
`scripts/check_reach.py` (kinematic reach for both arms), `scripts/grab_screenshots.py`, `test/test_warehouse_world.py`
(launch test; `RB3_TEST_MODEL=rb3_1200e_u` selects the second arm).
Screenshots (`docs/images/warehouse_*.png` in the workspace) come from `make_warehouse_world.py --shots DIR` (adds 4 cameras) +
`grab_screenshots.py`.

## RB3-1200E vs RB3-1200E_U (from `rb3_description/robots/*/joint.yaml` and `link.yaml`)
Not identical: the 1200E has a 0.1484 m lateral shoulder offset (elbow y = -0.1484, wrist1 y = +0.1484), the _U has none; wrist2/wrist3 origins differ
((0,-0.1107,0)/(0,0,0.1107) vs (0,-0.1107,0.1107)/(0,0,0)); link masses and inertias differ; each has its own meshes. Base height
0.1692 m, link lengths 0.5669 / 0.5224 m, joint limits ±3.14 rad and 3.14 rad/s are the same. The model README notes a 0.1692 vs 0.1655 m base-height
discrepancy against the documentation (not changed).

## Gripper
`tool:=vacuum` mounts the existing PLACEHOLDER 4-cup vacuum tool (`rb3_gripper`, mounted at `tcp`, flange at z = 0, tool length 0.071 m, about 0.6 kg).
The custom gripper is not in the workspace; replace the tool xacro behind the `tcp` interface when it is ready. The world does not depend on it.
No suction logic is started (`suction_objects:=none`).

## Not verified / open
- Rated payload and reach of both arms: no datasheet in the workspace (UNVERIFIED). Joint effort limits in the yaml are placeholders.
- All layout dimensions other than the brief's are my assumptions; package masses and friction are invented.
- `check_reach.py` is kinematics only (tool down, joint limits, no collisions); it is not a MoveIt result.
- Known issue outside this package: `rb3_vision/cloud_frame_fix.py` raises `AttributeError: rclpy.exceptions.RCLError` at shutdown (harmless, not modified).
