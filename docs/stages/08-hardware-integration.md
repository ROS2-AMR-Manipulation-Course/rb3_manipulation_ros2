# Stage 8 Report - Ethernet hardware integration (8a to 8c, no hardware motion)

Date: 2026-11-11. Scope approved: 8a (read-only investigation), 8b (SDK build and driver patches), and the new package `rb3_hardware`. **Nothing was run against a robot or a controller.**

## 1. Implemented
- Read the rbpodo SDK (v0.16.14) and the upstream driver; findings in [08a-investigation.md](08a-investigation.md).
- Built the SDK into `~/rbpodo_install` (no sudo) and built the driver on Jazzy.
- New package `rb3_hardware`: a ros2_control `SystemInterface` plugin (`rb3_hardware/RB3HardwareInterface`) derived from `rbpodo_hardware` with safety patches, plus a guarded `hardware.launch.py`. Upstream `rbpodo_ros2` is back on `main`, unmodified.
- Bring-up procedure for you to run: [../hardware_bringup.md](../hardware_bringup.md).

## 2. Files created / modified
| File | Change |
|------|--------|
| `src/rb3_hardware/` (package.xml, CMakeLists.txt, `rb3_hardware.xml`, include/, src/, launch/, test/, README.md) | new |
| `src/rb3_description/robots/rb_6dof.ros2_control.xacro` | real-hardware plugin now `rb3_hardware/RB3HardwareInterface`; new `speed_bar` param (default 0.1) |
| `src/rb3_description/robots/rb3_1200e*.urdf.xacro` | new `speed_bar` arg |
| `docs/hardware_bringup.md`, `docs/stages/08a-investigation.md`, this report | new |
| `src/rbpodo_ros2` | branch `rb3/hardware-safety-patches` (commit `e1dd4b3`) holds the first version of the patches; checked out `main`, working tree clean |

## 3. Architecture and design decisions
```mermaid
flowchart LR
  L[hardware.launch.py<br/>guards] --> X[rb3_description xacro]
  X -->|use_fake_hardware=true| M[mock_components]
  X -->|false| P[rb3_hardware plugin]
  P -->|TCP 5000 commands / 5001 data| C[RB3 control box]
  L --> CM[ros2_control_node<br/>controllers_fake / controllers_hw.yaml]
  CM --> P
  CM --> M
```
Decisions and reasons:
- **Own package, not an upstream edit:** `rb3_hardware` copies the structure of `rbpodo_hardware` (as you asked), so upstream stays pristine.
- **Speed bar** is a parameter, default 0.1, instead of the upstream forced 1.0 (`rbpodo_hardware/src/robot.cpp:47`). It throws if the value is outside (0, 1] or the control box rejects it.
- **Connection loss or state older than 0.5 s:** `read()`/`write()` return ERROR and one best-effort `move_stop` is attempted, instead of the upstream FATAL log followed by dereferencing an empty value.
- **Launch guards:** `robot_ip` required (IPv4, no default); `confirm_hardware:=true` required unless fake; `cb_simulation` defaults to `true`; `speed_scaling` capped at 0.1 unless `allow_high_speed:=true`.
- Servo streaming (`move_servo_j`) through `joint_trajectory_controller` is kept as upstream does it; SDK `move_j` blocks are not used.
- `rbpodo_msgs` stays a dependency (the node exposes its services).

## 4. Build and run
```bash
cd ~/work_ros2/rb3_manipulation_ws
source /opt/ros/jazzy/setup.bash
export CMAKE_PREFIX_PATH=$HOME/rbpodo_install:$CMAKE_PREFIX_PATH
colcon build --packages-up-to rb3_hardware
source install/setup.bash
# no robot, no network:
ros2 launch rb3_hardware hardware.launch.py robot_ip:=192.168.0.10 use_fake_hardware:=true
```
Real or control-box-simulation runs: see [hardware_bringup.md](../hardware_bringup.md). **You** run those.

## 5. Tests
| Test | Command | Result | Status |
|------|---------|--------|--------|
| SDK builds and installs to a local prefix | `cmake` / `cmake --install` | OK | TESTED |
| `rbpodo_msgs`, `rbpodo_hardware`, `rb3_hardware` build on Jazzy | `colcon build` | OK; only an upstream `on_init(HardwareInfo)` deprecation warning | TESTED |
| Plugin library has no unresolved dependencies | `ldd` | 0 not found | TESTED |
| xacro hardware block (real branch vs fake branch) | `xacro ...` | `rb3_hardware/RB3HardwareInterface` with `cb_simulation`, `robot_ip`, `speed_bar` vs `mock_components/GenericSystem` | TESTED |
| Launch refuses: no IP, bad IP, no confirm, confirm not true/false, speed > 0.1 | `colcon test` | 6 cases refuse with the expected message | TESTED |
| Fake-hardware graph: both controllers active, real plugin not loaded | `colcon test` | pass | TESTED |
| Lint (flake8, pep257, uncrustify, lint_cmake, xmllint) | `colcon test` | 34 tests, 0 failures (cppcheck skipped, 7) | TESTED |
| Driver against a controller or its simulation | - | never connected | UNVERIFIED |
| Speed bar actually applied on the control box | - | not run | UNVERIFIED |
| Connection-loss and stale-state behaviour | - | not run | UNVERIFIED |
| Reformatted C++ (`uncrustify --reformat`) behaviour | - | builds; not run | UNVERIFIED |
| Plugin loading through `ros2 control` with the real plugin | - | not run: loading it connects to `robot_ip` | UNVERIFIED |

## 6. Known limitations and open questions
- `rb3_hardware` needs the rbpodo SDK to build (`CMAKE_PREFIX_PATH`), even for fake-hardware use.
- Loading the real plugin connects to the IP during `on_init`; never launch it with a real IP by accident.
- Controller firmware / SDK compatibility with your RB3-1200: unknown, check the pendant.
- Meaning of `robot_state == 1` and how a protective stop appears on the data channel: unverified.
- Servo parameters (`t1`, `t2`, `gain`, `alpha`) defaults, 30 Hz update rate and `open_loop_control: true` in `controllers_hw.yaml`: not reviewed with you.
- Gripper control path and model: unknown (placeholder gripper only).
- State uses `jnt_ref` (reference), not measured position.
- Cartesian and velocity interfaces are patched the same way but not intended for use.
- None of the `rb3_*` packages except `rbpodo_ros2` are under git, so only the upstream commit exists.

## 7. Recommended next stage
Stage 9 (real-robot testing) only after you: (1) sign off `docs/hardware_bringup.md`, (2) check the firmware, (3) decide the servo parameters and control rate, and (4) confirm Gate 0. Rung 1 is read-only (connect, read joint states). I will not start Stage 9 on my own.
