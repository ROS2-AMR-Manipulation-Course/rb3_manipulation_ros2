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

## Pick from camera measurements (`task:=pick_from_vision`, V5a plan, V5b execute)
Picks the box that the pick-zone stopper is holding ([vision_box_tracking.md](vision_box_tracking.md)). Plan only by default. **`execute:=true` works only with `use_sim_time:=true` and `suction:=true`.** That guards against a mistake; it is not a safety function. Never use it with a real robot.

> The planning scene shows only what the camera reports, plus the blocks below. **It is not proof that the rest of the cell is empty** (limits in [vision_box_tracking.md](vision_box_tracking.md)).

```bash
ros2 launch rb3_moveit_config sim_moveit.launch.py world:=warehouse tool:=vacuum suction:=true rviz:=false   # terminal 1
ros2 launch rb3_vision pick_zone.launch.py                                                                   # terminal 2
ros2 service call /pick_zone/set_enabled std_srvs/srv/SetBool "{data: true}"      # terminal 3; wait for state "holding"
ros2 launch rb3_mtc vacuum_mtc.launch.py task:=pick_from_vision use_sim_time:=true                 # plan only
ros2 launch rb3_mtc vacuum_mtc.launch.py task:=pick_from_vision use_sim_time:=true execute:=true   # Gazebo: pick it
ros2 service call /pick_zone/continue std_srvs/srv/Trigger                        # after VISION_PICK_DONE: run on
```
- **Used only if** (otherwise `VISION_REJECTED reason`, exit code 6, planning scene untouched, no fall-back to the scene file): state `holding`; class small/medium/large (`unknown`: stop and wait for the operator); size within 25 mm of the class; whole box inside the zone and between the rails; standing on the belt; 5 camera frames newer than the held measurement, the newest at most 1 s old, each showing that box unmoved; no cut-off or unrecognised object at the held box; **nothing visible in or near the strip the held box hides** (below).
- **Planning scene:** the belt packages of the scene file are removed. The held box (`vision_<id>`) and every other measured box are added with measured size and pose, 2 mm above the belt. The static cell and pallet boxes still come from the scene file.
- **Planning gap:** while a box is picked, every other box is planned larger: `box_gap` = 3 cm on each side and on top (the picked box keeps its measured size; the output shows `SCENE_GAP`). Camera blocks, which already have a 1 cm margin, grow by 2 cm so that they keep the same smallest gap. This applies to all vacuum tasks. A tall box 5 cm beside the held box can now leave no path. **Joint tracking is still unsolved with it** (results below).
- **Belt ends (V5a-2):** two blocks (`vision_end_neg`, `vision_end_pos`), between the rails, as tall as the tallest known box (+1 cm or what was seen), from |x| = 0.65 to 0.92. A cut-off object makes that end's block start 1 cm inside its visible inner edge. A block that reaches the held box rejects the data.
- **Unrecognised objects (V5b):** each becomes a block (`vision_region_<n>`) around its visible points, 1 cm larger.
- **Hidden space (V5b):** every measured or unrecognised object hides the space behind it, seen from the camera. That space is blocked (`vision_shadow_<n>`, as tall as the object, in the object's own angle, starting 5 mm from its sides). The camera position is a setting (`vision.camera_*`, checked against the simulated world by a test). **With a real camera it must be measured; a wrong value puts the blocks in the wrong place.**
- **Next to the held box (V5b):** it gets no hidden-space blocks (they walled it in: the large box could not be carried away). Instead the pick is rejected when any visible object reaches the strip it hides, plus 1 cm. For a large box this strip is about 4.6 cm beside it when centred, up to about 6.6 cm at the zone limit; move the neighbour away. A box of a known size cannot lie in that strip completely unseen. **A small unknown object completely inside it is missed.**
- **Belt lock (V5b):** before moving, the program locks the held belt (`/pick_zone/set_pick_active`): `continue` is refused. It unlocks only after a delivery (`VISION_PICK_DONE`; the belt stays stopped until `continue`). After a failure (`VISION_PICK_FAILED`) it stays locked until the stopper is disabled; check the arm and the box first.
- **State checks (V5b):** before each of the three motions and before suction on, the stopper must still hold the same box and must not have left `holding` (`VISION_ABORT` otherwise). **A motion that is already running is not stopped**, and the lock does not stop a belt started by other means (the stopper then goes to `fault` and commands it off).
- **Speed (V5b):** this task uses 0.15 of the velocity and acceleration limits (`vision.velocity_scale`, `vision.acceleration_scale`); the other tasks stay at 0.2.
- Output: `VISION_BOX`, `VISION_OBSTACLE`, `VISION_BLOCKED`, `VISION_HIDDEN`, then `RESULT` / `EXECUTION` / `SUCTION` lines. `VISION_PLAN_OUTDATED` (plan only, exit 6) if the stopper left `holding` while planning. `ros2 launch` itself exits 0 whatever the node returns.
- **Bins are not seen by the camera**, and each run starts counting bin slots again. A second camera pick of the same size is planned to the same place in the bin, **where the first box may still lie. Empty the bin first.** The test moves each delivered box away. This must be solved before a continuous cycle (V5c).
- Settings: `config/vacuum_task.yaml`, `vision:`. Checks: `src/vacuum/vision_input.cpp`; subscriptions and lock: `src/vacuum/vision_source.cpp`.
- **Not a safety function.**

### Results (**TESTED**, Gazebo headless, `rb3_1200e`, 2026-11-27, V5b)
| Check | Result |
|---|---|
| `test_vision_input` (made-up data: accepted case, rejections, end/region/hidden blocks, spacing next to the held box; hidden blocks compared with calculated sight lines for 6 box poses) | 18 of 18 pass |
| planning: 10 held boxes; other boxes; cut-off boxes at both ends; stacked and touching boxes fully inside obstacles; 2 cm beside a held large box refused, 10 cm planned; guards for `execute` | pass (`test_vacuum_vision_plan`; arm did not move) |
| data the planner used against Gazebo truth (10 held boxes, same run) | position at most 1.5 mm, size 1.3 mm, yaw 0.6 deg |
| **10 executed picks in a row, three sizes, two full runs** | **20 of 20 delivered** completely inside the bin of their size (Gazebo truth); belt not reported running during any pick; no path tolerance error; 37 to 45 s per pick |
| second box on the belt (picks 2, 3, 7 of each run) | moved less than 5 mm |
| `continue` during a pick | refused |
| stopper disabled during the first motion | that motion finished, suction stayed off, nothing more moved |
| suction service missing | pick failed, belt stayed locked until disable |
| `test_vacuum_plan`, `test_scene_utils` | pass |
| fresh build from empty folders (`--packages-up-to rb3_mtc rb3_vision`, 10 packages) | builds |

**`pick_place_all` (no camera; shares `node.cpp`) is not reliable**, with or without V5b. Executed in headless Gazebo, `rb3_1200e`: with the V5b code 4 of 4 placed in 2 of 3 runs; with the previous commit (`60c420e`) in 1 of 2 runs. In both failed runs suction did not reach `pkg_s2` (16 mm in the V5b run, 27 mm in the other; limit 15). In the `60c420e` failure `pkg_s2` ended 23 mm from where it started, at the same start pose as in the good runs; what moved it, and when, is not known (its pose was not recorded in the V5b failure). Too few runs to compare how often it happens. Not fixed.

**Failures on the way (all in simulation):**
- At speed 0.2, one run stopped at pick 6: the base joint lagged 0.104 rad (limit 0.100). The other run at 0.2 passed that pick. No such error in the two runs at 0.15. **Two runs do not prove it cannot happen** (about the same error was seen before with other tasks). The limit was not changed.
- At 0.2, another run was refused at pick 7: the test had placed the second box 0.9 cm from the turned held box (calculation error in the test; now 3.9 cm).
- With hidden-space blocks around the held box too, the large box got no plan and the medium box one.
- Before the hidden-space blocks, a large box hid about 4 cm of a lower box beside it, so that obstacle was too small (this also applied to V5a).

### With the 3 cm planning gap (**TESTED**, Gazebo headless, `rb3_1200e`, 2026-11-27)
The table above is the version without the gap (commit `ae72735`).

| Check | Result |
|---|---|
| `test_vision_input` (2 new gap tests), `test_vacuum_plan` (new: 2 cm from another box gives no plan; 6 cm, or no gap, gives a plan), `test_scene_utils` | pass |
| planning from camera data (`test_vacuum_vision_plan`) | passes. The touching-boxes case was **changed**: it now expects **no plan** (5 cm free beside a taller box); both boxes must still be inside obstacles |
| 10 executed camera picks, three sets, in order | set 1: 10 of 10. **Set 2: failed at pick 2** while moving to the box: base joint lagged 0.119 rad, `wrist2` 0.109 rad (limit 0.100); picks 3 to 10 did not run. Set 3 (together with the software stop): 10 of 10 |
| `pick_place_all`, 10 recorded runs (before the software stop was added) | all four delivered in **5 of 10**; the other 5 failed carrying `pkg_s2` (`wrist2` lagged 0.102 to 0.114 rad). No box moved more than 0.9 mm while not carried; smallest recorded gap 27 mm |
| the same without the gap, 10 recorded runs | 8 of 10; 2 joint lag failures. In one run the carried large box hit `pkg_s2` (pushed 56 mm) |

**Not known:** whether the gap causes more joint lag (few runs; the paths have not been compared). The 0.1 rad limit was not changed.

**Other failures while testing the gap:** one planning run failed on the old touching-boxes expectation; in another the pick program printed its refusal and never exited (the exit bug below).

**Exit bug (fixed):** when the pick program refused its arguments at once, it could stop its ROS thread before the thread had started, and then waited for ever. It now waits until the thread runs. A test (6 refused runs on one busy CPU) failed at attempt 2 before the fix; after it, all attempts exited in three runs of the test (18 of 18). The two-finger program `src/gripper/mtc_node.cpp` ends in a similar way and was **not** changed or tested for this.

**Not tested:** `rb3_1200e_u`, the real robot or camera, picking while another box is closer than the test distances, the camera's view with the arm over the belt during a motion (the data is read once, before the arm moves), an unrecognised object during an executed pick, a stopper process that dies during a pick. The gripper MTC tests were not rerun.

## Software stop for the cell (simulation only)

> **This is NOT an emergency stop and not a safety function.** It is ordinary software: it can be slow, hang, crash or lose messages. A real robot and conveyor need a **physical, safety-rated emergency stop** that works without any of this. Never use this in its place, and never change or bypass the robot's own safety functions for it.

`rb3_sim/scripts/cell_stop.py` starts with the warehouse world.
```bash
ros2 service call /cell/stop std_srvs/srv/Trigger     # stop; it stays stopped
ros2 service call /cell/reset std_srvs/srv/Trigger    # allow commands again; restarts nothing
ros2 topic echo /cell/stop_state                      # "ok" or "stopped: ..." (10 times a second)
```
| Part | After a stop |
|---|---|
| Belt (`conveyor_node.py`) | stops; refuses to start. Also if the stop signal is missing for 1 s |
| Arm | `cell_stop` tells MoveIt to stop and cancels every goal of the arm controller; while stopped it also cancels new arm goals that it sees (after they have started) |
| Vacuum pick program (executing, `use_sim_time`) | starts nothing without the "ok" signal; checks before each motion and before changing suction; ends with `CELL_STOP ...`, exit code 7 |
| Suction | left as it is. The program does not use its automatic release after a failure if the cell is stopped, so a held box stays held |
| Pick-zone stopper | goes to `fault`; refuses enable and continue until reset. `disable` clears the fault |

**Recover (you decide each step; nothing happens by itself):** look at the arm, box and belt; `reset`; clear the stopper with `set_enabled false`; if a box is still held, remember that releasing it (`/vacuum/set_suction`, `data: false`) **drops it from where it is**. The arm stays where it stopped: there is no automatic way home. In Gazebo the simplest recovery is to restart the simulation.

**Does not cover:** commands sent straight to Gazebo (for example the belt's roller topic) or to the suction service; the gripper (two-finger) tasks and other worlds; a belt node that has died (the rollers keep their last speed); a restart of `cell_stop` (it starts as "ok", so a stop is forgotten, though nothing restarts by itself). The pick program only needs the signal with `use_sim_time:=true`.

### Results (**TESTED**, `test_cell_stop_sim`, Gazebo headless, `rb3_1200e`, 2026-11-27)
| Stop pressed while | Result (two runs of 7 tests, both passed) |
|---|---|
| nothing moves | belt, stopper and pick program refuse; reset starts nothing |
| the belt moves | reported stopped after 2 to 3 ms; the box travelled on 0 to 1 mm |
| the arm moves to the box | arm still after 79 to 80 ms, at most 0.004 rad further; suction not switched on |
| the arm carries the box | arm still after 120 ms, 0.005 rad further; **box stayed held** |
| the arm leaves the released box | arm still after 9 ms, 0.001 rad further |
| a goal is sent straight to the arm controller while stopped | cancelled; no joint movement measured |
| `cell_stop` is killed with the belt running | belt reported stopped after about 1 s (992 to 995 ms); belt and pick program refused |

Each run also checked that the arm could move again after a reset. Also passed on the final code: all 7 `rb3_vision` tests (new: the stopper's software stop), 4 `rb3_sim` tests (warehouse world and belt, presets, launch), 4 planning test files, 10 of 10 camera picks, and a fresh build from empty folders (10 packages). The two-finger tasks, other `rb3_sim` world tests and `rb3_hardware` tests were not run.


**The times and distances are from the simulation only.** Gazebo's position-controlled joints and rollers stop almost at once; they say nothing about how a real robot or conveyor stops.

## Files
`config/vacuum_task.yaml` (all distances, speeds 0.2 of the limits, 0.15 for camera picks, slots), scene from `rb3_sim/config/warehouse_scene.yaml` (generated by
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
