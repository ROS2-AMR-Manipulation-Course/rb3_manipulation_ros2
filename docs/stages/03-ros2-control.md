# Stage 3 Report - ros2_control

Date: 2026-11-06

## 1. Implemented
New package `rb3_control` (fake-hardware launch, hardware controller config, shared trajectory tests); refined `rb3_sim/config/sim_controllers.yaml`. Upstream `rbpodo_ros2` unchanged. Details and findings: [ros2_control.md](../ros2_control.md).

## 2. Files created / modified
| File | Change |
|------|--------|
| `src/rb3_control/{package.xml,CMakeLists.txt}` | new |
| `src/rb3_control/config/controllers_fake.yaml` | new |
| `src/rb3_control/config/controllers_hw.yaml` | new, never launched, flagged values |
| `src/rb3_control/launch/fake.launch.py` | new, optional RViz via `rviz:=true` |
| `src/rb3_control/test/trajectory_checks.py`, `test_fake_trajectory.py`, `test_sim_trajectory.py` | new, 7 checks x 2 targets |
| `src/rb3_sim/config/sim_controllers.yaml` | updated: limit enforcement, tolerances |
| `docs/ros2_control.md`, this report, `README.md` | new / updated |
| skill `references/ros2-control-gazebo.md`, `workflows/03-ros2-control.md` | updated with findings |

## 3. Design decisions
- Fake reuses the upstream xacro (no duplicate description); fake launch hard-wires `use_fake_hardware:=true`.
- Hardware launch file deferred to Stage 8 (driver cannot build without the SDK, so it could not be tested); only the reviewed config exists.
- `enforce_command_limits: true` and per-joint tolerances added after tests showed out-of-limit and NaN goals were otherwise accepted/reported as success.
- Same controller and action names on all targets.

## 4. Build and run
See "Run" in [ros2_control.md](../ros2_control.md).

## 5. Tests
| Test | Result | Status |
|------|--------|--------|
| Build `rb3_control`, `rb3_sim` | succeeds | TESTED |
| Fake: both controllers active; 7 trajectory checks | pass | TESTED |
| Sim (Gazebo): same 7 checks | pass; tracking 9.0e-03 rad; hold drift 3.7e-11 rad / 30 s | TESTED |
| `rb3_sim` launch tests after config change | pass | TESTED |
| Orphan processes after runs | none | TESTED |
| `fake.launch.py rviz:=true` rendering | node starts; GL window not available offscreen | UNVERIFIED |
| Hardware config, limits, `open_loop_control`, 30 Hz | not run, no SDK, no robot | UNVERIFIED |

## 6. Known limitations
- Joint limits (+-3.14 rad, 3.14 rad/s) are unverified; limit enforcement is only as good as these numbers.
- NaN goals are accepted by the controller (robot does not move, result is SUCCEEDED); callers must validate.
- Gazebo hold lag limits sim speed to roughly 1 rad/s with the current tolerances.
- Fake hardware proves controller logic only.
- `controllers_hw.yaml` is untested and includes one non-upstream setting (`enforce_command_limits: true`), flagged for review.

## 7. Recommended next stage
Stage 4 (MoveIt 2 configuration): new `rb3_moveit_config`, `arm` group and `tcp`, controllers wired to `joint_trajectory_controller`, launch for fake and Gazebo. Before it, please run `ros2 launch rb3_control fake.launch.py rviz:=true` to confirm RViz shows the robot.
