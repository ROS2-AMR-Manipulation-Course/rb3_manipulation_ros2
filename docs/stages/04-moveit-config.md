# Stage 4 Report - MoveIt 2 configuration

Date: 2026-11-06

## 1. Implemented
New package `rb3_moveit_config`: SRDF with group `arm` and state `home`, scripted self-collision matrix, KDL kinematics, joint limits with placeholder accelerations, Pilz limits, controller wiring, launch files for fake hardware and Gazebo, and shared tests. Upstream `rbpodo_ros2` unchanged. Details: [moveit_config.md](../moveit_config.md).

## 2. Files created / modified
| File | Change |
|------|--------|
| `src/rb3_moveit_config/` (package.xml, CMakeLists.txt, config/*, launch/*, scripts/compute_collision_matrix.py, test/*) | new |
| `docs/moveit_config.md`, this report, `README.md` | new / updated |
| skill `references/moveit2.md`, `workflows/04-moveit-config.md` | updated with findings |

## 3. Design decisions
- Plans on the fake description (kinematically identical to the Gazebo one); no controllers in the MoveIt package.
- OMPL + Pilz with default configs; CHOMP dropped; KDL kept until Stage 5 measures it.
- Collision matrix by a script that follows the Setup Assistant method (the GUI was not used); clearly labelled in the SRDF and docs.
- Acceleration limits are 2.0 rad/s^2 placeholders (user-approved approach), scaling 0.1.
- Only `home` as a named state; no `ready`.

## 4. Build and run
See "Run" in [moveit_config.md](../moveit_config.md).

## 5. Tests
| Test | Result | Status |
|------|--------|--------|
| Build; SRDF valid XML | ok | TESTED |
| FK `tcp` at zero pose (fake, Gazebo) | (0.0000, -0.2074, 1.3692) | TESTED |
| Collision matrix, 10,000 samples | 8 pairs disabled, 13 kept; zero pose valid | TESTED |
| OMPL plan with time parameterization (fake, Gazebo) | success, 0.240 rad/s max (<= 0.314) | TESTED |
| Pilz PTP plan (fake, Gazebo) | success | TESTED |
| Obstacle: plan fails, then recovers | pass | TESTED |
| Plan and execute through the controller and back home (fake, Gazebo) | errors <= 9.2e-04 rad | TESTED |
| One RViz with `rviz:=true`, none with `rviz:=false` | confirmed (offscreen start) | TESTED |
| RViz MotionPlanning rendering | not seen | UNVERIFIED |
| IK success rate, Cartesian paths | Stage 5 | UNVERIFIED |
| Limits (position, velocity, acceleration, Cartesian) vs datasheet | no data | UNVERIFIED |

## 6. Known limitations
- `move_group` segfaults (exit -11) on SIGINT shutdown; functionality unaffected.
- Acceleration limits are placeholders; velocity/position limits unverified.
- Scripted collision matrix uses random sampling (seed 1); rare collisions could be missed.
- No end effector; the TCP is still the Stage 1 flange offset.
- No hardware launch file.

## 7. Recommended next stage
Stage 5 (kinematics and planning): FK/IK round trips with success rates (KDL vs pick_ik, which needs an `apt` install I would propose), Pilz LIN and Cartesian paths, collision cases, singularity and limit tests. Before it, please open `ros2 launch rb3_moveit_config demo.launch.py` and confirm RViz shows the robot and Plan & Execute works.
