# Stage 6 Report - Parallel gripper (PLACEHOLDER, simulation only)

Date: 2026-11-06

## 1. Implemented
Because no gripper data was available, a clearly labelled **placeholder** two-finger gripper (`rb3_gripper`) was added to fake hardware, Gazebo and MoveIt (user-approved: "use placeholder gripper for simulation"). Details: [gripper.md](../gripper.md). Upstream `rbpodo_ros2` unchanged.

## 2. Files created / modified
| File | Change |
|------|--------|
| `src/rb3_gripper/` (package.xml, CMakeLists.txt, urdf/placeholder_gripper.xacro, urdf/rb3_fake.urdf.xacro, config/gripper_controller.yaml) | new |
| `src/rb3_sim/` (xacro, `sim.launch.py`, `package.xml`, both worlds) | `with_gripper` option; worlds use bullet-featherstone |
| `src/rb3_control/` (`fake.launch.py`, `package.xml`) | `with_gripper` option; description via `rb3_gripper/urdf/rb3_fake.urdf.xacro` |
| `src/rb3_moveit_config/` (srdf, urdf.xacro, moveit_controllers, joint_limits, launches, collision script, tests) | gripper group, end effector, states, controller, limits; 20 disabled pairs |
| `docs/gripper.md`, this report, `docs/moveit_config.md`, `README.md`, skill files | new / updated |

## 3. Design decisions
- Primitive-box gripper, mimic right finger, `gripper_tcp` as a new frame (upstream `tcp` kept).
- `GripperActionController` (single joint, GripperCommand) so MoveIt's simple controller manager works.
- Gazebo physics changed to bullet-featherstone for the mimic constraint; earlier stage tests re-run.
- `with_gripper` off by default in Stage 2-3 packages, always on in MoveIt.

## 4. Build and run
See "Run" in [gripper.md](../gripper.md).

## 5. Tests
| Test | Result | Status |
|------|--------|--------|
| xacro expands, `check_urdf` parses with gripper | pass | TESTED |
| Controllers active, `gripper_tcp` FK (0, -0.2894, 1.3692) (fake, Gazebo) | pass | TESTED |
| Close, open, partial width, over-range command, mimic (fake, Gazebo) | pass | TESTED |
| MoveIt plan and execute `closed`/`open` (fake, Gazebo) | pass | TESTED |
| Grasp a cube, hold it, move 0.217 m, release (Gazebo) | pass | TESTED |
| Stage 4 arm tests with gripper (fake, Gazebo) | pass | TESTED |
| Stage 2-3 suites on bullet-featherstone (rb3_sim 2, rb3_control 14) | pass | TESTED |
| DART engine mimic | right finger does not move | TESTED (failure, cause of the engine change) |
| Gripper dimensions, limits, force, TCP vs a real gripper | no data | UNVERIFIED |
| Grasp from a table, slip under acceleration, hardware control path | not tested | UNVERIFIED |
| RViz rendering of the gripper | not seen | UNVERIFIED |

## 6. Known limitations
See [gripper.md](../gripper.md#known-limitations). Main points: all numbers invented, flange assumption and `gripper_tcp` unverified, vertical finger opening at the zero pose, `max_effort` ignored by the controller, no hardware path.

## 7. Recommended next stage
I recommend sending me the real gripper's model, datasheet and interface when available, so the placeholder can be replaced before Stage 7. The next stage is either Stage 5 (kinematics and planning, skipped so far; IK needs `pick_ik` or a KDL benchmark, with an `apt` install I would propose) or Stage 7 (MTC, needs `ros-jazzy-moveit-task-constructor-*` installed, with approval). Stage 5 first is the lower-risk path because MTC pick-and-place relies on IK and orientation choices. Please also open `ros2 launch rb3_moveit_config demo.launch.py` and confirm the gripper shows in RViz.
