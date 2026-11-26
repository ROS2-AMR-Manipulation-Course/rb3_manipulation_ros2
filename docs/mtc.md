# MoveIt Task Constructor (`rb3_mtc`), sub-stages 7a to 7e

**Warning: with the shipped settings the gripper program plans and then EXECUTES.** `config/mtc_params.yaml` has `execute: true` and `keep_alive: true`, so every `mtc.launch.py` command moves whatever robot the running `move_group` controls, and the node stays running afterwards. Use it only with fake hardware or Gazebo; **never with a real robot**. To plan only, pass an overrides file (see Run). The vacuum program ([vacuum_mtc.md](vacuum_mtc.md)) is plan-only by default. The gripper is the PLACEHOLDER one ([gripper.md](gripper.md)); cube and table poses are placeholders that match `rb3_sim/worlds/rb3_pick_place.sdf`. Status: **TESTED** = run on 2026-11-06, output seen; **UNVERIFIED** = not checked. Sub-stages 7a to 7e are done. Stage 8 (hardware) is not started.

Installed: MTC 0.1.8 (`core`, `msgs`, `visualization`, `capabilities`, `demo`), installed by you. Stage and property names were taken from the installed headers in `/opt/ros/jazzy/include/moveit/task_constructor` and from the demo `pickplace.py`.

## Run
```bash
source /opt/ros/jazzy/setup.bash && cd ~/work_ros2/rb3_manipulation_ws && source install/setup.bash
# terminal 1: a MoveIt stack (fake hardware, or Gazebo)
ros2 launch rb3_moveit_config demo.launch.py
#   or: ros2 launch rb3_moveit_config sim_moveit.launch.py world:=rb3_pick_place.sdf      (then add use_sim_time:=true below)
# terminal 2: PLAN ONLY (adds the table and cubes to the planning scene, plans, prints the result, exits)
printf 'mtc:\n  ros__parameters:\n    execute: false\n    keep_alive: false\n' > /tmp/plan_only.yaml
ros2 launch rb3_mtc mtc.launch.py task:=pick target_object:=red_cube overrides:=/tmp/plan_only.yaml
ros2 launch rb3_mtc mtc.launch.py task:=home overrides:=/tmp/plan_only.yaml
ros2 launch rb3_mtc mtc.launch.py task:=pick_place target_object:=red_cube overrides:=/tmp/plan_only.yaml   # pick + place into the storage box
ros2 launch rb3_mtc mtc.launch.py task:=pick_place_all overrides:=/tmp/plan_only.yaml                        # red, blue, yellow in sequence (7e)
# execute (the shipped default; simulation / fake hardware only): leave out overrides:=; in Gazebo add use_sim_time:=true
colcon test --packages-select rb3_mtc      # about 11 minutes; read the note below first
```
The node prints `RESULT task=... solutions=N error_code=...`, `BEST_COST`, and, when nothing is found, `FAILURE_EXPLANATION`. Exit code 0 = ok (for `pick_place_all`: all objects placed), 2 = no solution, 3 = configuration error, 4 = execution failed (prints `EXECUTION error_code=`; 1 = success). Parameters in `config/mtc_params.yaml` can be overridden with `overrides:=/path/file.yaml` (a yaml with `mtc: ros__parameters: ...`). To look at the solutions in RViz, add the "Motion Planning Tasks" panel and start the node with `keep_alive: true` (the shipped default) (**UNVERIFIED**: RViz was never opened).

**Tests and the shipped settings:** the test runs recorded since the package merge used a temporary copy of the installed `mtc_params.yaml` with `keep_alive: false`, and `execute: false` for all tests except `test_mtc_vision_pick` (`execute: true`). With `keep_alive: true` a test that does not override it waits for the node to exit.

## Package
```
rb3_mtc/  include/rb3_mtc/{common,gripper,vacuum}/
          src/common/     scene_utils (planning-scene boxes), task_utils (task and planner setup); used by both programs
          src/gripper/    config, tasks, perception, mtc_node   -> rb3_mtc_node
          src/vacuum/     config, tasks, node                   -> vacuum_mtc_node (docs/vacuum_mtc.md)
          config/         mtc_params.yaml, vacuum_task.yaml, no_overrides.yaml
          launch/         mtc.launch.py, vacuum_mtc.launch.py
          test/           test_scene_utils.cpp (gtest), test_mtc_*.py, test_vacuum_plan.py
```
This page describes the gripper tasks. Their library holds the scene helper, the parameter loader and the task builders. Their node only reads parameters, adds the scene, plans and reports. No pose, distance or name is hard-coded in C++.

## Tasks
| Task | Stages |
|------|--------|
| `home` (7a) | `CurrentState` -> `MoveTo` named state `home` (joint interpolation, arm group) |
| `pick_place` (7c, 7d) | the `pick` stages -> `Connect` "move to place" (OMPL) -> `Place` container: `GeneratePlacePose` (`place.position`, cube centre in the storage box) -> `ComputeIK` -> detach/open gripper/forbid collision -> retract (Cartesian, world +z) -> optional `MoveTo` home (`place.return_home`). With `execute: true` the best solution is sent to `move_group`'s `ExecuteTaskSolutionCapability` |
| `pick_place_all` (7e) | one `pick_place` task per object in `objects` order, each into its own slot `place.slot.<object>` (falls back to `place.position`). Stops at the first object that cannot be planned (exit 2) or executed (exit 4). After each object the scene is updated: the object is moved to its slot as an obstacle instead of being reset. Prints `SEQUENCE placed=N/3 dry_run=<bool> order=[...]`. With `execute: false` this is a **dry run**: every object is assumed to land in its slot |
| `pick` (7b) | `CurrentState` -> `MoveTo` open gripper -> `Connect` (OMPL RRTConnect, arm group) -> `Pick` container: approach (Cartesian, world -z, 5 to 12 cm) -> `SimpleGrasp` (`GenerateGraspPose` about the object z axis in 90 degree steps -> `ComputeIK` -> allow gripper/object collision -> `MoveTo` closed -> attach object) -> lift (Cartesian, world +z, 5 to 12 cm) |

Grasp geometry: the IK frame is `gripper_tcp` turned 180 degrees about x so the tool axis points down onto the cube, and shifted 1 cm along the tool axis (`grasp.z_offset`) so the finger tips stay 5 mm above the table (placeholder finger length). All distances are in the yaml.

## Results (**TESTED**, plan-only, fake hardware; the pick also on Gazebo)
| Case | Result |
|------|--------|
| gtest: box collision object geometry | pass |
| `home` task | 1 solution |
| `pick` red / blue / yellow cube | 9 / 7 / 7 solutions (one run: 9 / 8 / 4) |
| `pick` repeated 10 times (blue cube) | solutions per run: 4, 5, 5, 10, 7, 7, 7, 8, 6, 5 (no run without a solution) |
| Pick in Gazebo (`sim_moveit` with `rb3_pick_place.sdf`, `use_sim_time:=true`) | red cube 8, yellow cube 7 solutions |
| Cube 2.5 m away (unreachable) | 0 solutions: `compute ik (0/5): no IK found` |
| Cube sunk into the table | 0 solutions: `compute ik (0/5): eef in collision: gripper_left_finger - table` |
| 12 cm cube (gripper opens 9 cm) | 0 solutions: `compute ik (0/5): eef in collision: gripper_left_finger - red_cube` |
| Unknown `target_object` | error message, exit code 3 |
| `rb3_moveit_config` suite after the SRDF change (7 launch tests) | pass |
No processes were left running after the runs. Upstream `rbpodo_ros2` unchanged.

## Results of 7c / 7d (**TESTED**)
| Case | Result |
|------|--------|
| `pick_place` plan-only, fake hardware | 10 solutions (cost about 29) |
| Place target 2.5 m away | 0 solutions with a failure explanation |
| Execution in Gazebo (headless, `rb3_pick_place.sdf`, scale 0.3), red cube, **10 consecutive runs** with robot and cube reset between runs | **10 / 10**: execution code 1, cube ends at about (0.70, 0.00, 0.435), inside the box; ~20 s per run |
Earlier batches before the fixes below: 1/10, 9/10, 9/10, 8/10 (kept here because the failure modes are the useful part).

## Findings from 7c / 7d
6. **Controller end velocity:** MTC's Cartesian segments end with a tiny non-zero velocity and `joint_trajectory_controller` rejects such goals ("Velocity of last trajectory point ... is not zero"). `allow_nonzero_velocity_at_trajectory_end: true` is set in `controllers_fake.yaml` and `sim_controllers.yaml` only; `controllers_hw.yaml` is unchanged and needs a decision before hardware use.
7. **Gripper timing:** closing on the cube ends by stall, which takes longer than the 1 s `allowed_goal_duration_margin`; now 5 s in `moveit_controllers.yaml` (TIMED_OUT aborts before).
8. **Exact contact flickers as a collision:** a cube touching the box floor made `compute ik` fail in 1 of 10 runs, and a cube resting on the table made `move_group` cancel the lift ("path became invalid") in 2 of 10. Place target is 1.5 mm above the floor; the planning-scene table is 2 mm lower than the world table.
9. **Gripper joint lower limit** is -0.001 (1 mm slack) in the placeholder xacro: a simulated finger resting at 0 can read a hair below it, and MTC then rejects the start state as out of bounds. (Shifting the SRDF `open` state instead made planning fail, so it stays 0.)
10. `cleanScene` only removes attached objects that really are attached (it printed "Attached body not found" errors before).
11. Between test runs the robot is sent home and the gripper opened directly on the controllers, otherwise the next plan starts from the end pose.

## Results of 7e (**TESTED**)
| Case | Result |
|------|--------|
| Dry-run sequence, fake hardware | 3/3 planned, order red, blue, yellow |
| Unreachable blue slot (2.5 m away) | red placed, stops at blue: `placed=1/3`, yellow never attempted |
| Executed in Gazebo, slots at 7 cm pitch (x 0.63 / 0.70 / 0.77), 1 run | red and blue placed, **yellow failed**: `gripper_base` touched `box_front` (execution aborted, cube left at z 0.517) |
| Executed in Gazebo, slots at 6 cm pitch (x 0.64 / 0.70 / 0.76), 3 runs, then 6 more runs | **9 / 9** sequences placed 3/3, every cube within 3 cm of its slot (in practice within 1 mm), z 0.435; about 66 s per sequence |

The placeholder gripper base is 6 x 12 cm, so a cube at x 0.63 or 0.77 leaves it exactly touching a wall (0 mm). The slots now keep 1 cm to each wall and 1 cm between cubes. A different gripper needs different slots.

## Findings from 7e
12. **`execute` default (history):** at stage 7e the yaml default was changed to `false`, because a plain `mtc.launch.py` would otherwise move the robot. **The current yaml has `execute: true` again** (see the warning at the top).
13. Placed cubes must stay in the planning scene at their slot; resetting them (the single-object start-up behaviour) would make later plans collide with, or ignore, a cube that is really there.
14. `place.slot.<object>` overrides `place.position`; tests that override the place target must override the slot.

## Findings
1. **C++ message defaults:** `geometry_msgs::msg::Quaternion` defaults to `w = 1`. Setting only `x = 1` (as the Python demo does, where `w` defaults to 0) gave an unnormalised quaternion, a 90 degree tilt, and every IK candidate collided with the table. Set `w = 0` explicitly.
2. **SRDF `gripper` group must list the finger links.** The group only had the left finger joint, so MTC allowed collisions with the left finger but not the mimic right finger and "close gripper" failed with "Goal state is in collision". `rb3.srdf` now lists both finger links in the group; the earlier gripper tests still pass.
3. **Launch parameter order:** the `task` value from the launch argument lost against a `task:` key in the yaml, so `task:=home` silently ran the pick. Those two keys now exist only as launch arguments.
4. `PlanningSceneInterface` creates its own node, so the MTC node spins in an executor thread; it prints a harmless "Publisher already registered for node name 'mtc'" warning.
5. The number of solutions varies per run (4 to 10) because OMPL and the grasp sampling are randomised; the task always finds at least one.

## Not covered / UNVERIFIED
- Different object orders, object counts above 3 and a different box: not tried. Placing in a row relies on the slots in the yaml, nothing computes them.
- Execution only in Gazebo at scale 0.3 with the placeholder gripper; nothing on hardware. Speed scale 0.1 default is used for plans; 0.3 only in the test overrides.
- `move_group` still exits -11 on shutdown (unchanged, not investigated).
- RViz Tasks panel.
- Reach with the real gripper and a measured TCP: all geometry here is placeholder. Solution quality (cost) is not evaluated beyond being reported.
- The scene (table, cubes) is duplicated by hand between `mtc_params.yaml` and the Gazebo world file.
