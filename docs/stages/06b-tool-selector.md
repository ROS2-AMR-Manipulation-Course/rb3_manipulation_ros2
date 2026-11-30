# Stage 6b-1 Report - Tool selector (two-finger, vacuum, marker)

Date: 2026-11-11. Scope approved: 6b-1 only (selector, descriptions, MoveIt wiring). Vacuum suction (6b-2) and marker strokes (6b-3) are not started. **All tools are PLACEHOLDERS (invented geometry); simulation and fake hardware only.**

## 1. Implemented
- `tool:=none|two_finger|vacuum|marker` selector (default `auto`: `with_gripper:=true` still means `two_finger`, so existing launches and tests are unchanged).
- Rigid placeholder vacuum and marker tools, each with its own TCP frame and a common `tool_tcp` frame.
- Per-tool MoveIt SRDF with a generated collision matrix, and an arm-only controller list for tools without joints.
- The selector is wired through `rb3_gripper`, `rb3_control`, `rb3_sim` and `rb3_moveit_config` (fake and Gazebo).

## 2. Files created / modified
| File | Change |
|------|--------|
| `src/rb3_gripper/urdf/{tool_select,vacuum_tool,marker_tool}.xacro` | new |
| `src/rb3_gripper/urdf/rb3_fake.urdf.xacro` | uses the selector |
| `src/rb3_sim/urdf/rb3_1200e_sim.urdf.xacro`, `src/rb3_sim/launch/sim.launch.py` | selector, `tool` arg, gripper spawner only for `two_finger` |
| `src/rb3_control/launch/fake.launch.py` | `tool` arg, gripper spawner only for `two_finger` |
| `src/rb3_moveit_config/launch/{move_group,demo,sim_moveit}.launch.py`, `config/rb3.urdf.xacro` | `tool` arg; SRDF and controller file chosen per tool |
| `src/rb3_moveit_config/config/rb3_{none,vacuum,marker}.srdf`, `moveit_controllers_arm_only.yaml` | new |
| `src/rb3_moveit_config/scripts/compute_collision_matrix.py` | `--tool` option |
| `src/rb3_moveit_config/test/tool_checks.py`, `test_tool_{none,vacuum,marker,two_finger}_fake.py`, `test_tool_{vacuum,marker}_sim.py`, `CMakeLists.txt` | new tests |
| `docs/gripper.md`, this report | updated / new |

## 3. Design decisions
- `eff_tool` is resolved once in `tool_select.xacro`, so xacro files and launch files share one rule.
- `two_finger` keeps `gripper_tcp`, group `gripper`, end effector `hand` and arm tip `gripper_tcp` (Stage 7 depends on them); `tool_tcp` is an extra frame at the same pose.
- Vacuum and marker use arm tip `tool_tcp`, a links-only group (`vacuum`, `marker`) and an end effector (`hand`, `pen`) for later MTC attach/detach.
- Tool axis is link6 `-y` for all tools; TCP offsets from the flange: two-finger 0.082 m, vacuum 0.071 m, marker 0.075 m along the axis plus 0.136 m below it (pen points down at home); all from invented geometry.
- `move_group.launch.py` defaults to `two_finger`, so `demo`/`sim_moveit` behave as before.

## 4. Build and run
```bash
cd ~/work_ros2/rb3_manipulation_ws
colcon build --packages-select rb3_gripper rb3_sim rb3_control rb3_moveit_config
source install/setup.bash
ros2 launch rb3_moveit_config demo.launch.py tool:=vacuum        # or marker / two_finger / none
ros2 launch rb3_moveit_config sim_moveit.launch.py tool:=marker
```

## 5. Tests
| Test | Result | Status |
|------|--------|--------|
| `check_urdf` for none / two_finger / vacuum / marker (fake) and auto / vacuum / marker (sim) | all parse | TESTED |
| Fake: controllers (no `gripper_controller` unless two_finger), `tool_tcp` = tool TCP, offset and direction, zero pose collision-free, plan and execute a joint goal and back | 4/4 for each of none, vacuum, marker, two_finger | TESTED |
| Gazebo (headless): same 4 checks for vacuum and marker | 4/4 each. Marker failed 3 times on its first attempts (Gazebo reported the model could not be built), then passed 3 of 3 on a clean rerun; cause not found | TESTED, flaky start unexplained |
| Collision matrices (10,000 samples, seed 1): vacuum 20 pairs (regenerated for the 4-cup design), marker 15 pairs (regenerated for the pencil-holder design) disabled | written to the SRDFs | TESTED |
| Existing suites: `rb3_sim` 2/2, `rb3_control` 2/2 (fake + sim trajectories), `rb3_moveit_config` moveit, gripper and planning-sim suites | pass | TESTED |
| `test_planning_fake` | failed once (`test_p07_ompl_avoids_box_on_straight_path`, OMPL returned failure); passed 12/12 on two isolated reruns | TESTED, one unexplained failure |
| MTC on the fake stack, execute and keep_alive overridden off: home 1, pick 10, pick_place 10 solutions | OK | TESTED |
| `rb3_mtc` test suite (`test_mtc_plan`, `test_mtc_execute`, `test_mtc_sequence`) | **fail/timeout** because `src/rb3_mtc/config/mtc_params.yaml` now has `execute: true` and `keep_alive: true` (file changed 2026-11-10, after the Stage 7 report, not by this stage), so the node never exits. Not re-run with the params restored; I did not edit that file | UNVERIFIED |
| Vacuum / marker on a real robot, mass and inertia, real dimensions | not covered | UNVERIFIED |

## 6. Known limitations
- All three tools are invented placeholders; vacuum and marker are rigid with no suction and no pen contact yet.
- `rb3_mtc` and the world files still assume the two-finger tool.
- The per-tool SRDFs duplicate the arm part; a change to the arm needs all four files updated.
- Joint limits for the finger joints remain in `joint_limits.yaml` for tools without fingers (harmless in the tests).

## 7. Recommended next sub-stage
6b-2 (vacuum: suction service, attach/detach in Gazebo, MTC pick test). Before that, please decide whether `execute: true` / `keep_alive: true` in `mtc_params.yaml` is intended; if yes the MTC tests need to pass overrides, if not I can restore the defaults. I will not start 6b-2 until you approve.

## Update: vacuum tool redesigned
The vacuum placeholder was redrawn as a 4-cup tool following a reference picture (see `docs/gripper.md`); a vendor CAD file was not used. Neither is in this repository. Vacuum fake 4/4 and Gazebo 4/4 (3 runs) pass after regenerating the collision matrix. The Gazebo "link0 has no inertial" start failure appeared again on a run started right after another; with processes cleaned between runs it passed 3 of 3 (cause is probably leftover processes, not proven).

## Update: marker tool redesigned
The marker placeholder was redrawn after a reference picture (see `docs/gripper.md`). An attempt to use `meshes/marker_gripper.stl` was dropped and its generated collision hulls removed; the reference pictures, the STL and a vendor CAD file are not in this repository (permission to share them was not confirmed). Marker fake 4/4 and Gazebo 4/4 (2 runs) pass. The earlier Gazebo "model could not be built" failure was most likely caused by another stack (a fake-hardware demo) still publishing `/robot_description`; once only one stack ran it did not recur.

Marker orientation update: the pen was turned perpendicular to the tool axis so it points down at the home pose; collision matrix regenerated (15 pairs); marker fake 4/4 and Gazebo 4/4 (2 runs). Test runs used `ROS_DOMAIN_ID=77`: two ROS stacks on the same domain crashed `move_group` (parameter-event exception) and made Gazebo spawn the wrong `/robot_description`. Run one stack per domain.

## 6b-2 Vacuum suction (placeholder, simulation only)
Added: `rb3_sim/scripts/vacuum_node.py` (service `/vacuum/set_suction`, topics `/vacuum/suction`, `/vacuum/attached`), three Gazebo `DetachableJoint` plugins in `rb3_1200e_sim.urdf.xacro` (only for `tool:=vacuum`), launch wiring in `sim.launch.py`, `test/vacuum_checks.py`, `test/test_vacuum_sim.py`. Details and limits in `docs/gripper.md`.

| Check | Result | Status |
|---|---|---|
| Far from any cube: suction refused, nothing attached | passes | TESTED |
| MoveIt pose goals (tool pointing down) to above a cube and onto its top face; suction attaches `cube_blue` (6.4 mm, tilt 3.4 deg); lift 0.6 m: cube follows (rises 0.142 m); other cubes untouched; carry 0.1 m sideways; release: cube rests at the new place; lift away: cube stays | 3 tests, passed 3 of 5 full runs before the retry was added; a failed run was a `CONTROL_FAILED` (joint path tolerance 0.1002 vs 0.1 rad) on the first large move, cause not found; the test now retries that move once (4 of 4 runs after that, the retry never triggered) | TESTED, flaky first move |
| Regression: vacuum empty-world 4/4, marker Gazebo 4/4, two-finger grasp 1/1 | pass | TESTED |
| MTC pick-and-place with the vacuum tool | not done (rb3_mtc is built around the two-finger grasp) | NOT DONE |
| Real vacuum gripper, pressure, payload, cups wider than the cube | not covered | UNVERIFIED |

Findings: the `DetachableJoint` plugin attaches at start-up (all cubes were carried away by the arm until detached); `ros_gz_bridge` loses Pose_V entity names; two stacks on one ROS domain or Gazebo partition interfere (use separate `ROS_DOMAIN_ID` and `GZ_PARTITION`).
