# Kinematics and planning (Stage 5)

Fake hardware and Gazebo only; **no real robot**. Tip frame: `gripper_tcp` (PLACEHOLDER gripper, see [gripper.md](gripper.md)); planning frame `link0` (identical to `world`). Status: **TESTED** = run on 2026-11-06, output seen; **UNVERIFIED** = not checked.

## Run
```bash
source /opt/ros/jazzy/setup.bash && cd ~/work_ros2/rb3_manipulation_ws && source install/setup.bash
ros2 launch rb3_moveit_config demo.launch.py kinematics:=kdl        # default
ros2 launch rb3_moveit_config demo.launch.py kinematics:=pick_ik    # alternative (ros-jazzy-pick-ik installed by you)
# IK benchmark against a running move_group:
ros2 run rb3_moveit_config benchmark_ik.py --samples 300 --label kdl
colcon test --packages-select rb3_moveit_config --event-handlers console_direct+   # about 8 minutes, all launch tests of the package
```

## IK solver comparison (300 poses, seed 1, **TESTED**)
Method: random joint states within +-3.0 rad, FK to the `gripper_tcp` pose, `/compute_ik` (collision checking off, 0.1 s timeout) from a random seed and from a seed within +-0.3 rad of the truth. Success = FK of the answer within 1 mm and 1 mrad of the target.

| Solver | Seed | Success | Median | p95 | Max pos / rot error |
|--------|------|---------|--------|-----|---------------------|
| KDL | random | 99.0% (297/300) | 2.6 ms | 18.9 ms | 9.5e-06 m / 9.6e-06 rad |
| KDL | near truth | 99.7% (299/300) | 0.4 ms | 1.3 ms | 9.9e-06 / 9.2e-06 |
| pick_ik 1.1.2 | random | 96.7% (290/300) | 7.2 ms | 37.5 ms | 1.0e-03 / 1.0e-03 |
| pick_ik 1.1.2 | near truth | 99.0% (297/300) | 3.7 ms | 12.5 ms | 9.9e-04 / 9.9e-04 |

**Recommendation: keep KDL** (`config/kinematics.yaml`, timeout 0.05 s). It is more accurate, faster and more reliable here. `config/kinematics_pick_ik.yaml` uses pick_ik defaults except thresholds set to 1 mm / 1 mrad; it hits those thresholds exactly, so its error is a setting, not a limit. With 300 samples the difference (99.0% vs 96.7%) is small; I did not tune pick_ik. The poses are reachable by construction, so this says nothing about unreachable targets or about joint-limit-heavy regions beyond +-3.0 rad. A regression test (60 poses, KDL, >= 95%) is part of `colcon test`.

## Test results (**TESTED**, fake hardware unless noted)
| Area | Test | Result |
|------|------|--------|
| FK | base rotation (0.5, 1, pi/2, pi, -2 rad) keeps radius and height | max deviation 5.6e-17 m; base = pi puts y at +0.2894 (zero pose -0.2894) |
| FK | `/compute_fk` vs TF at pose Q1 after executing it | 7e-16 m; tcp (0.963, 0.118, 0.706) |
| OMPL | pose goal to the FK of Q1, 5 repeats | 5/5 succeeded, durations 4.74 to 4.79 s, end within 3 mm |
| Pilz | LIN +5 cm in z | success, 11 points, max deviation from the line 0.01 mm |
| Pilz | PTP to a pose goal | success |
| Cartesian | `/compute_cartesian_path` +8 cm in z | fraction 1.000 |
| Cartesian | 6 cm square in the horizontal plane | fraction 1.000, 23 points |
| Collision | same Cartesian line through a box | fraction 0.000 (blocked) |
| Collision | OMPL joint goal when a 6 cm box blocks the straight joint-space path | success, 90 points, 0 in collision (checked per point) |
| Collision | attached 5 cm cube next to a box that touches only the cube | valid without the cube, **invalid with it** |
| Collision | goal inside an obstacle (Stage 4) | fails |
| Limits | goal at 3.13 rad | success |
| Limits | goal beyond the limit (3.34 rad) | success reported, but peak position in the plan is 3.1400 rad (see findings) |
| Limits | pose goal 3 m above the robot | fails (99999) |
| Singularity | Cartesian path straight up 0.5 m from the fully stretched home pose | fraction 0.000, no crash |
| Singularity | 20 pose goals within +-0.05 rad of home | 20/20 planned |
| Execution (fake) | OMPL execute to Q1 at scaling 0.1 / 0.3 | planned 4.75 s / 2.58 s, wall 4.87 s / 2.69 s, final error 1.0e-03 rad |
| Execution (Gazebo) | same | planned 4.75 s / 2.58 s, wall 4.84 s / 2.64 s, final error 9.1e-04 / 7.2e-04 rad |

## Findings
1. **A joint goal beyond the limit is not rejected.** A goal at 3.34 rad returned SUCCESS; the plan ends at 3.14 rad, i.e. it was clamped to the limit and does not reach what was asked. Callers (MTC, applications) must compare the reached state with the request. The test asserts that no plan leaves the limits.
2. `/check_state_validity` ignores objects attached to the scene; attached objects must be added to the request's `robot_state` (the attached-object test does this).
3. Home (all zeros) is a fully stretched, singular pose: Cartesian motion upward from it gives fraction 0. Use a bent pose as the start for Cartesian work (Q1 = [0.4, 0.5, 1.0, -0.6, 0.5, 0.3] in the tests).
4. Generic duration check: at scaling 0.1 / 0.3 the executed time equals the planned time plus about 0.1 s; durations scale with the factor (acceleration limits are placeholders, so absolute times are not meaningful).

## Not covered / UNVERIFIED
- Joint limits (+-3.14), velocity, acceleration and the gripper TCP are unverified or invented, so reach and timings are indicative only.
- Collision geometry uses the upstream meshes; no table, no real environment (pick-and-place world is Stage 10).
- Orientation pose goals toward a table (e.g. gripper pointing down) are not defined yet; the gripper opening axis is a placeholder.
- pick_ik was not tuned; IKFast was not generated.
- Hard accelerations, payload, and anything on real hardware.
