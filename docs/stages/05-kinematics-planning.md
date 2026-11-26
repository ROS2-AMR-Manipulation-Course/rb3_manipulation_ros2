# Stage 5 Report - Kinematics and planning

Date: 2026-11-06

## 1. Implemented
IK benchmark script, selectable IK solver (KDL or pick_ik), 12 planning tests on fake hardware and an execution test on fake and Gazebo. Details and tables: [kinematics_planning.md](../kinematics_planning.md). Upstream `rbpodo_ros2` unchanged.

## 2. Files created / modified
| File | Change |
|------|--------|
| `src/rb3_moveit_config/scripts/benchmark_ik.py` | new IK round-trip benchmark |
| `config/kinematics_pick_ik.yaml` | new alternative solver config |
| `launch/move_group.launch.py`, `demo.launch.py` | `kinematics:=kdl|pick_ik` argument (OpaqueFunction) |
| `test/planning_checks.py`, `test_planning_fake.py`, `test_planning_sim.py`; `moveit_checks.py` (scale/constraints options); `CMakeLists.txt`, `package.xml` | new tests |
| `docs/kinematics_planning.md`, this report, README, skill files | new / updated |

## 3. Design decisions
- Tests call MoveIt services and actions from rclpy (`moveit_py` is not installed).
- IK compared on reachable-by-construction poses, collision checking off, so the solver alone is measured.
- Recommendation: keep KDL; pick_ik stays selectable.

## 4. Build and run
See "Run" in [kinematics_planning.md](../kinematics_planning.md).

## 5. Tests
| Test | Result | Status |
|------|--------|--------|
| IK, 300 poses: KDL 99.0% / 99.7%, pick_ik 96.7% / 99.0% (random / near seed) | >= 95% target met by both | TESTED |
| FK analytic and vs TF | pass | TESTED |
| OMPL pose goal x5, Pilz LIN and PTP, Cartesian line and square (fraction 1.000) | pass | TESTED |
| Collision: blocked Cartesian path, plan around a box, attached object, goal in obstacle | pass | TESTED |
| Limits and unreachable goals, singular pose | pass; beyond-limit goal is clamped (finding 1) | TESTED |
| Execution vs scaling (fake and Gazebo) | pass | TESTED |
| Full suite `colcon test` (7 launch-test files) | 100% passed, no orphan processes | TESTED |
| Limits, accelerations, TCP vs real data; table-top orientation goals; pick_ik tuning | not done | UNVERIFIED |

## 6. Known limitations
See [kinematics_planning.md](../kinematics_planning.md#not-covered--unverified). Notable: MoveIt clamps a beyond-limit joint goal and still reports success.

## 7. Recommended next stage
Stage 7 (MoveIt Task Constructor) toward pick-and-place needs `ros-jazzy-moveit-task-constructor-*` installed (apt candidate exists; I would propose the exact command and wait for your approval). Before it I recommend (a) sending the real gripper data so the placeholder can be replaced, and (b) deciding the grasp approach direction, because the placeholder gripper's finger opening is vertical at the zero pose. Stage 8 (hardware) needs the rbpodo SDK installed. Please also confirm RViz shows the robot and gripper (still not seen by me).
