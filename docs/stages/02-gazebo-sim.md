# Stage 2 Report - Gazebo Harmonic simulation (headless)

Date: 2026-11-06

## 1. Implemented
New package `rb3_sim`: sim description of the `rb3_1200e`, world, minimal controllers, launch file and a headless launch test. Upstream `rbpodo_ros2` unchanged. Details: [gazebo_simulation.md](../gazebo_simulation.md).

## 2. Files created / modified
| File | Change |
|------|--------|
| `src/rb3_sim/package.xml`, `CMakeLists.txt` | new |
| `src/rb3_sim/urdf/rb3_1200e_sim.urdf.xacro` | new |
| `src/rb3_sim/config/sim_controllers.yaml` | new |
| `src/rb3_sim/worlds/rb3_empty.sdf` | new |
| `src/rb3_sim/launch/sim.launch.py` | new |
| `src/rb3_sim/test/test_sim_launch.py` | new |
| `docs/gazebo_simulation.md`, this report, `README.md` | new / updated |
| skill `references/ros2-control-gazebo.md`, `workflows/02-gazebo-sim.md` | updated with findings |

## 3. Design decisions
See "Design decisions and findings" in the simulation doc. Main points: sim-only effort override (upstream effort 10 cannot hold the arm), placeholder `base_mount` link, no paused start, direct `gz sim` launch with long shutdown timeouts.

## 4. Build and run
```bash
source /opt/ros/jazzy/setup.bash && cd ~/work_ros2/rb3_manipulation_ws
colcon build --packages-select rbpodo_description rb3_sim && source install/setup.bash
ros2 launch rb3_sim sim.launch.py
colcon test --packages-select rb3_sim --event-handlers console_direct+
```

## 5. Tests
| Test | Result | Status |
|------|--------|--------|
| Build | succeeds | TESTED |
| `check_urdf`, `gz sdf -k` | valid | TESTED |
| Sim description vs upstream (joints, axes, origins, limits except effort, meshes, masses) | identical | TESTED |
| Controllers active, `/joint_states`, TF zero pose `[0.000, -0.207, 1.369]` | as expected | TESTED |
| Drift over 30 s | 2.6e-05 / 2.9e-05 rad (2 runs) | TESTED |
| Real-time factor | 0.999 | TESTED |
| Launch test twice, orphans after | passed, none | TESTED |
| Gazebo GUI | not run | UNVERIFIED |
| Physical plausibility (effort, damping, payload) | no manufacturer data | UNVERIFIED |

## 6. Known limitations
- Effort 500 N·m and the 1 kg `base_mount` are sim placeholders, not RB3 data. Joint limits (+-3.14), inertials and the TCP offset remain unverified from Stage 1.
- No joint damping/friction is modeled; behavior under motion is untested (Stage 3).
- Only the zero pose was tested for holding. Other poses and payloads: untested.
- Collision meshes are heavy (~100.7k triangles) but the real-time factor is 0.999 with no contacts other than the base; it may drop during planning/contact tasks.
- `headless:=false` untested.

## 7. Recommended next stage
Stage 3 (ros2_control): proper controller configurations (fake / sim / hardware files), trajectory-goal tests (accept, reject out-of-limit, preempt), tracking error, and use the `sim_effort_limit` finding to check whether tests need joint damping.

## Addendum: Stage 2b - pick-and-place world (approved by the user)
Added `src/rb3_sim/worlds/rb3_pick_place.sdf` (table, storage box, red/blue/yellow 5 cm cubes; all placeholders, listed in [gazebo_simulation.md](../gazebo_simulation.md)), `test/test_pick_place_world.py`, and changed the `headless` launch default to `false`. Tests: world valid; cubes at rest (0.0 m movement over 20 s); robot hold unchanged; real-time factor 1.000; both launch tests pass with no orphans (all TESTED). Not checked: how the world looks in the GUI, and grasping (needs the gripper, Stage 6).
