# Vacuum pick-and-place with MoveIt Task Constructor (warehouse cell, in `rb3_mtc`)

SIMULATION / FAKE HARDWARE ONLY. Never run against the real robot. Uses the PLACEHOLDER 4-cup vacuum tool (`rb3_gripper`,
`tool:=vacuum`, group `vacuum`, end effector `hand`, IK frame `vacuum_tcp`) and the software suction of `rb3_sim`'s warehouse world
(`/vacuum/set_suction`, std_srvs/SetBool). The world is described in [warehouse_world.md](warehouse_world.md). These files were the `rb3_vacuum_mtc` package before it was merged into `rb3_mtc`.

## What it does
A package on the belt is taken to the bin of its zone: small -> A, medium -> B, large -> C (override with `zone:=D` for rejects).
```
CurrentState -> Connect "move to grasp" -> [approach (down), grasp pose IK] -> (suction on) -> attach package ->
lift -> Connect "move to place" -> [lower (down), place pose IK] -> (suction off) -> detach -> retreat (up) -> home
```
Suction is a service, not a stage (MTC has no service stage). So:
- **plan-only** (`execute:=false`, default) plans the whole chain as one task and prints `RESULT task=full ... solutions=N`.
- **execute** (`execute:=true`) cuts the chain at the two suction events: `grasp` task (plan + execute), service call (on),
  `carry` task (plan + execute from the real state), service call (off), `release` task. A failure after "suction on" releases the suction.
  Exit codes: 0 ok, 2 no solution, 3 configuration error, 4 execution failed, 5 suction failed.
The grasp/place yaw is tried in several 90 degree steps (`Alternatives` of `ComputeIK(GeneratePose)`). Two small packages share bin A (slots +-0.10 m).

## Run
```bash
source /opt/ros/jazzy/setup.bash && cd ~/work_ros2/rb3_manipulation_ws && colcon build --packages-up-to rb3_mtc && source install/setup.bash
# A) plan only, fake hardware (no Gazebo, no suction):
ros2 launch rb3_moveit_config demo.launch.py tool:=vacuum rviz:=false        # terminal 1
ros2 launch rb3_mtc vacuum_mtc.launch.py task:=pick_place_all suction:=false   # terminal 2
# B) Gazebo warehouse, executed (simulation):
ros2 launch rb3_moveit_config sim_moveit.launch.py world:=warehouse tool:=vacuum suction:=true rviz:=false [model_id:=rb3_1200e_u] [headless:=true]   # terminal 1
ros2 launch rb3_mtc vacuum_mtc.launch.py task:=pick_place target_object:=pkg_l1 execute:=true use_sim_time:=true   # terminal 2
ros2 launch rb3_mtc vacuum_mtc.launch.py task:=pick_place_all execute:=true use_sim_time:=true model_id:=rb3_1200e   # all 4 packages
```
Arguments of `vacuum_mtc.launch.py`: `task` (pick_place | pick_place_all), `target_object` (`pkg_s1`, `pkg_m1`, `pkg_l1`, `pkg_s2`; the pallet packages are not graspable),
`zone` (A-D, default by size), `model_id`, `execute`, `suction`, `use_sim_time`, `keep_alive`, `log_level:=debug` (why a plan is rejected), `overrides` (extra yaml).
Restart the simulation between execute runs (the packages end up in the bins). `colcon test --packages-select rb3_mtc --ctest-args -R test_vacuum_plan` runs the plan-only test on fake hardware.
`sim_moveit.launch.py` opens RViz by default (`rviz:=false` to skip it). Pass `tool:=vacuum` and `suction:=true`: its default tool is `two_finger`, and the warehouse preset starts without suction.
Use the same `model_id` in both terminals.

## Plan from camera measurements (`task:=pick_from_vision`, stage V5a: PLAN ONLY)
Plans the pick of the box that the pick-zone stopper is holding ([vision_box_tracking.md](vision_box_tracking.md)). **`execute:=true` is refused.** It only listens to the camera and stopper topics; it commands neither belt nor arm.

> The planning scene shows only what the camera reports. **It is not proof that the belt is empty elsewhere** (limits in [vision_box_tracking.md](vision_box_tracking.md)).

```bash
ros2 launch rb3_moveit_config sim_moveit.launch.py world:=warehouse tool:=vacuum suction:=true rviz:=false   # terminal 1
ros2 launch rb3_vision pick_zone.launch.py                                                                   # terminal 2
ros2 service call /pick_zone/set_enabled std_srvs/srv/SetBool "{data: true}"      # terminal 3; wait for state "holding"
ros2 launch rb3_mtc vacuum_mtc.launch.py task:=pick_from_vision use_sim_time:=true
```
- **Used only if** (otherwise `VISION_REJECTED reason`, node exit code 6, planning scene untouched, no fall-back to the scene file): state `holding`; class small/medium/large (`unknown`: stop and wait for the operator); size within 25 mm of the class; whole box inside the zone and between the rails; standing on the belt; 5 camera frames newer than the held measurement, the newest at most 1 s old, each showing that box unmoved.
- **Planning scene:** the belt packages of the scene file are removed. The held box (`vision_<id>`) and every other box in those frames are added with measured size and pose, 2 mm above the belt. The static cell and pallet boxes still come from the scene file.
- **Belt ends (V5a-2):** two blocks (`vision_end_neg`, `vision_end_pos`) are always added: between the rails, as tall as the tallest known box (+1 cm or what was seen), from |x| = 0.65 (the camera cannot see a tall box completely beyond 0.653) to 0.92 (a box hanging over the belt end). When the camera reports a cut-off object in any of the frames, that end's block starts 1 cm inside its visible inner edge. If a block reaches the held box, the data is rejected. The fixed blocks alone cover only what cannot be fully seen: **the part of a box that reaches farther in is covered only because the detector reports it.**
- Output: `VISION_BOX`, `VISION_OBSTACLE`, `VISION_BLOCKED`, then the usual `RESULT task=full`. `VISION_PLAN_OUTDATED` (exit 6) if the stopper left `holding` while planning.
- Settings: `config/vacuum_task.yaml`, `vision:`. Checks: `src/vacuum/vision_input.cpp`; subscriptions: `src/vacuum/vision_source.cpp`. `ros2 launch` itself exits 0 whatever the node returns.
- Not a safety function. A plan is not proof that the pick can be executed.

### Results (**TESTED**, Gazebo headless, `rb3_1200e`, 2026-11-27, V5a-2, two full runs in a row)
| Check | Result |
|---|---|
| `test_vision_input` (made-up data: accepted case, every rejection, end blocks) | pass |
| 10 boxes stopped by the belt, planned from camera data | 20 of 20 planned, 10 solutions each; arm did not move, no suction; empty-end blocks start at 0.65 |
| data the planner used against Gazebo truth (same runs) | position at most 1.8 mm, size 1.3 mm, yaw 0.7 deg |
| one completely visible box on each side of the held one | both added as obstacles, plan found |
| large box across the visible limit, 7 poses at both ends (x +-0.50 to +-0.649, yaw 0 / 40 / 70) | covered by the end block every time; it starts 16 to 23 mm inside the box's true inner edge; plan found (14 of 14) |
| `execute:=true`; zone rule that the held box cannot meet; state no longer `holding` | refused or rejected, nothing planned |
| `test_vacuum_plan`, `test_scene_utils`, all of `rb3_vision` (7 tests) | pass in both runs |

The first V5a-2 run failed two vision-related checks (a box missing, a block too large) because of the guide-rail noise and the depth outliers described in [vision_box_tracking.md](vision_box_tracking.md).

**Not tested:** execution, a cut-off object that reaches the held box in Gazebo (made-up data only), the other rejection reasons in Gazebo, `rb3_1200e_u`, the camera's view with the arm over the belt. The gripper MTC tests were not rerun.

## Files
`config/vacuum_task.yaml` (all distances, speeds 0.2 of the limits, slots), scene from `rb3_sim/config/warehouse_scene.yaml` (generated by
`rb3_sim/scripts/make_warehouse_world.py --scene-yaml`; MoveIt `world` frame = link0, i.e. Gazebo z minus the 0.20 m pedestal),
Paths are relative to `src/rb3_mtc`: `src/vacuum/tasks.cpp` (stages), `src/vacuum/node.cpp` (scene, execution, suction calls),
`launch/vacuum_mtc.launch.py`.

## Limits
- The suction is the box placeholder of `rb3_sim`: it attaches a package whose top face is within 15 mm of `vacuum_tcp` and
  tilted less than 15 degrees. There is no pressure, leak, payload limit or delay. The 0.16 x 0.09 m cup pattern overhangs the 0.15 m small package.
- Except with `pick_from_vision`, the planning scene uses nominal package poses. After a delivery the package is put into its bin slot (yaw 0) in the scene; its real rest pose is not read back.
- Collision matrix (`rb3_vacuum.srdf`) was computed for the RB3-1200E; it is reused for the 1200E_U (not recomputed).
- Fence, camera gantry and lamps are not in the planning scene.
- Rated payload of the arms is unknown (see `docs/warehouse_world.md`).
