# Stage 7 Report - MoveIt Task Constructor (sub-stages 7a to 7e)

Date: 2026-11-06. Scope approved: 7a, 7b, then 7c (place, plan-only) 7d (pick-and-place executed in Gazebo) and 7e (three-cube sequence, approved with defaults).

## 1. Implemented
New package `rb3_mtc` with a scene helper, parameter loader, `home` and `pick` task builders, a plan-only node, params yaml, launch file and tests. Details: [mtc.md](../mtc.md). Upstream `rbpodo_ros2` unchanged.

## 2. Files created / modified
| File | Change |
|------|--------|
| `src/rb3_mtc/` (package.xml, CMakeLists.txt, include/, src/, config/, launch/, test/) | new |
| `src/rb3_moveit_config/config/rb3.srdf` | `gripper` group now lists both finger links |
| `src/rb3_mtc` (pick_place task, execute option, tests `test_mtc_execute.py`) | extended |
| `rb3_moveit_config`: `move_group.launch.py` (execution capability), `moveit_controllers.yaml` (5 s margin) | modified |
| `rb3_sim`/`rb3_control` controller yaml (`allow_nonzero_velocity_at_trajectory_end`), `rb3_gripper` xacro (limit slack) | modified, sim/fake only |
| `src/rb3_mtc`: `pick_place_all` mode, `place.slot.*`, `test_mtc_sequence.py`, 2 plan tests; `execute` default now false | extended |
| `docs/mtc.md`, this report, `README.md`, skill files | new / updated |

## 3. Design decisions
- Library separate from node; every value in `mtc_params.yaml`.
- `Pick` + `SimpleGrasp` + `GenerateGraspPose` (as in the installed demo) instead of hand-building every stage.
- Plan-only; `ExecuteTaskSolutionCapability` is not loaded yet (7d).
- Tests start their own fake-hardware stack; the node is run through its launch file and its output is parsed.

## 4. Build and run
See "Run" in [mtc.md](../mtc.md).

## 5. Tests
| Test | Result | Status |
|------|--------|--------|
| gtest scene helper | pass | TESTED |
| Home task | 1 solution | TESTED |
| Pick red / blue / yellow cube (fake) | 9 / 7 / 7 solutions | TESTED |
| Pick, 10 repeats | every run had solutions (4 to 10) | TESTED |
| Pick in Gazebo, plan-only | red 8, yellow 7 solutions | TESTED |
| Unreachable cube, cube in table, too-wide cube, unknown object | fail with an explanation / error | TESTED |
| Existing `rb3_moveit_config` suite after the SRDF change | 7/7 pass | TESTED |
| `pick_place` plan-only (fake) | 10 solutions | TESTED |
| Pick-and-place executed in Gazebo, red cube, 10 runs | 10/10, cube ends in the box | TESTED |
| Place target unreachable | 0 solutions, explanation | TESTED |
| 3-cube dry run (fake); blocked slot stops the sequence | 3/3; stops at blue | TESTED |
| 3-cube sequence executed in Gazebo, 9 runs at 6 cm pitch | 9/9 | TESTED |
| Same at the first 7 cm pitch, 1 run | yellow failed (gripper base vs wall) | TESTED |
| Other object orders, other box sizes | not done | UNVERIFIED |
| RViz Tasks panel | not seen | UNVERIFIED |

## 6. Known limitations
See [mtc.md](../mtc.md#not-covered--unverified). Main points: plan-only, placeholder gripper/TCP/scene geometry, scene duplicated by hand between the yaml and the world file, variable solution count.

## 7. Recommended next sub-stage
Stage 8 (hardware integration, read-only investigation first), or further simulation work you name. Please approve one of them (hardware integration, read-only investigation first). Open items for you: confirm RViz shows the robot, cubes and Tasks panel; real gripper data; the grasp approach direction; decide `allow_nonzero_velocity_at_trajectory_end` for hardware.

(Previous text, before 7c/7d:)
7c (place into the storage box, plan-only), then 7d (combined pick-and-place and execution in Gazebo, which needs `move_group` to load `move_group/ExecuteTaskSolutionCapability`, a launch change in `rb3_moveit_config`). Please approve 7c, or 7c and 7d together, and confirm RViz shows the cubes and, if you run it, the Tasks panel with `keep_alive`.
