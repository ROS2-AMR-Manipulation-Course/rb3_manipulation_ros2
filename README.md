# RB3-1200 manipulation workspace

ROS 2 Jazzy workspace for a Rainbow Robotics RB3-1200 arm with a parallel gripper (Gazebo Harmonic, ros2_control, MoveIt 2, MoveIt Task Constructor).

> **Safety:** this controls a physical industrial robot. Everything here is simulation or fake hardware unless stated. Do not run the real driver (`use_fake_hardware:=false` with a robot IP) without a supervised, approved procedure. Never bypass the emergency stop.

## Status
| Stage | Topic | Status |
|-------|-------|--------|
| 1 | Robot description and TF (`rb3_1200e`) | done; core checks tested, RViz visual check and manufacturer limits pending. [Report](docs/stages/01-description-tf.md) |
| 2 | Gazebo Harmonic + pick-and-place world | done; tested headless (you confirmed the GUI shows the robot). [Report](docs/stages/02-gazebo-sim.md) |
| 3 | ros2_control (fake + sim) | done; fake and Gazebo tested, hardware config written but not run. [Report](docs/stages/03-ros2-control.md) |
| 4 | MoveIt 2 configuration (fake + Gazebo) | done; planning and execution tested, RViz panel not seen. [Report](docs/stages/04-moveit-config.md) |
| 5 | Kinematics and planning | done (fake + Gazebo); KDL kept over pick_ik. [Report](docs/stages/05-kinematics-planning.md) |
| 6 | Parallel gripper | done with a **PLACEHOLDER** gripper (simulation only; real gripper unknown). [Report](docs/stages/06-gripper.md) |
| 6b | Tool selector: two-finger, vacuum, marker | 6b-1 and 6b-2 done (placeholder tools; vacuum suction in Gazebo tested, MTC not extended). 6b-3 marker strokes not started. [Report](docs/stages/06b-tool-selector.md) |
| 6c | Mini production line (Gazebo conveyor world) | 6c-1 done: roller conveyor, cartons, bin; no picking yet. [Doc](docs/conveyor_world.md) |
| 6d | Drawing world (table, board, A2 sheet) | done: world + marker tool in Gazebo; centre reach tested, full-sheet reach with collisions not reliable. [Doc](docs/drawing_world.md) |
| 6e | Warehouse sorting cell (Gazebo world, both arms) | done: now part of `rb3_sim`. [Doc](docs/warehouse_world.md) |
| 6f | Vacuum pick-and-place with MTC in the warehouse | belt to zones A/B/C in Gazebo with both arms, placeholder suction; plan-only test on fake hardware. Now part of `rb3_mtc`. [Doc](docs/vacuum_mtc.md) |
| Vision V1-V5b | Camera picking from the conveyor (warehouse cell, vacuum tool) | **simulation only.** Boxes measured and tracked with the depth camera, belt stopped in the pick zone, one box picked per run using the camera data (`rb3_1200e`, headless Gazebo: 2 x 10 picks in a row delivered at commit `ae72735`; with the later 3 cm planning gap, see Known problems). A software stop for the simulated cell exists; it is **not** an emergency stop. The automatic cycle (V5c) is **not built**. [Camera](docs/vision_box_tracking.md), [picking](docs/vacuum_mtc.md) |
| 7 | MoveIt Task Constructor | 7a-7e done (home, pick, place, pick-and-place, 3-cube sequence executed in Gazebo) |
| 8 | Ethernet hardware integration | done, build and fake tests only; never run on a robot. [Report](docs/stages/08-hardware-integration.md) |
| 9 | Real-robot testing | not started |
| 10 | Pick-and-place on the real robot | not started (simulation picking: stages 6f, 7 and Vision above) |
| 11 | Documentation | ongoing |

## Layout
```
rb3_manipulation_ws/
├── src/rbpodo_ros2/          official Rainbow Robotics packages (own git repo, unmodified)
├── src/rb3_description/      URDF/xacro + meshes (rb3_1200e, rb3_1200e_u) + RViz display
├── src/rb3_sim/              Gazebo Harmonic simulation and worlds, incl. warehouse sorting cell (simulation only)
├── src/rb3_control/          controller configs (fake / hardware), fake launch, trajectory tests
├── src/rb3_gripper/          PLACEHOLDER parallel gripper (xacro, controller config)
├── src/rb3_moveit_config/    MoveIt 2 config (SRDF, limits, launch for fake and Gazebo)
├── src/rb3_mtc/              MoveIt Task Constructor tasks: gripper pick-and-place and vacuum pick-and-place
├── src/rb3_vision/           box measuring and tracking on the conveyor from the depth camera, stopping the simulated belt for a box in the pick zone (the vacuum arm can pick it in Gazebo, see docs/vacuum_mtc.md), simulated camera launch (tested in simulation only)
├── src/rb3_vision_msgs/      messages for tracked boxes
├── src/rb3_aruco/            ArUco marker detector for camera-based picking in simulation
├── src/rb3_hardware/         hardware interface with safety changes; needs the rbpodo SDK, never run on a robot
└── docs/              project documentation
```

## Setup
**Needs:** Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic. This workspace has been built and tested on one computer only.

**1. Get the code.** The official Rainbow Robotics packages are **not** part of this repository. Download them into `src/`; this workspace was made with commit `5e8294a`:
```bash
git clone <this-repository-url> rb3_manipulation_ws
cd rb3_manipulation_ws
git clone https://github.com/RainbowRobotics/rbpodo_ros2.git src/rbpodo_ros2
git -C src/rbpodo_ros2 checkout 5e8294a
```
**2. Install dependencies** (uses `sudo`; check the list it proposes). `rb3_hardware` is left out because it needs the rbpodo SDK ([hardware bring-up](docs/hardware_bringup.md)). These commands have **not** been tried on a fresh computer.
```bash
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src/rbpodo_ros2/rbpodo_description $(ls -d src/rb3_* | grep -v rb3_hardware) --ignore-src -r --skip-keys ament_python
```
**3. Build** the simulation packages (use a shell with only ROS Jazzy sourced, no other workspaces):
```bash
colcon build --packages-up-to rb3_mtc rb3_vision
source install/setup.bash
```

## Quick start
In each new terminal: `source install/setup.bash` (from the workspace folder).

Display the robot:
```bash
ros2 launch rb3_description display.launch.py
```
Simulate (headless): `ros2 launch rb3_sim sim.launch.py headless:=true`

Choose a test world with `world:=empty|pick_place|conveyor|drawing|warehouse` ([details](docs/gazebo_simulation.md#choosing-a-world)).

See [docs/robot_description.md](docs/robot_description.md) for validation commands.

## Camera picking in the warehouse cell (simulation only)
The overhead camera measures a box, the belt stops it in the pick zone, and the vacuum arm takes it to the bin for its size (small A, medium B, large C). **Gazebo only. Never use this with the real robot or conveyor: it is not a safety function.** You give the start and pick commands yourself; there is no automatic cycle yet.

Build first ([Setup](#setup)), and again after pulling changes. In **each** new terminal run `source install/setup.bash` from the workspace folder, then:
```bash
# terminal 1: Gazebo and the planner
ros2 launch rb3_moveit_config sim_moveit.launch.py world:=warehouse tool:=vacuum suction:=true rviz:=false
# terminal 2: box detector and belt stopper
ros2 launch rb3_vision pick_zone.launch.py use_sim_time:=true
# terminal 3: start the belt, wait until the state shows "holding" (then Ctrl+C), and pick
ros2 service call /pick_zone/set_enabled std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /pick_zone/state --qos-durability transient_local
ros2 launch rb3_mtc vacuum_mtc.launch.py task:=pick_from_vision use_sim_time:=true execute:=true   # without execute:=true: plan only
```
| Output | Meaning and what to do |
|---|---|
| `VISION_PICK_DONE` | delivered. The belt stays stopped; `ros2 service call /pick_zone/continue std_srvs/srv/Trigger` runs it on |
| `VISION_REJECTED reason` | the camera data was not accepted; nothing moved |
| `RESULT ... solutions=0` | no safe path was found (for example a box too close to the one being picked) |
| `VISION_PICK_FAILED` | the belt stays locked. Look at the arm and box in Gazebo |

Stop the belt and clear a lock or fault: `ros2 service call /pick_zone/set_enabled std_srvs/srv/SetBool "{data: false}"`.

**Software stop (belt and arm):** `ros2 service call /cell/stop std_srvs/srv/Trigger`, then `/cell/reset` to allow commands again. It leaves suction as it is and restarts nothing. **It is NOT an emergency stop**: a real cell needs a physical, safety-rated one. What it covers and how to recover: [docs/vacuum_mtc.md](docs/vacuum_mtc.md#software-stop-for-the-cell-simulation-only).

- **Test one pick per Gazebo session.** The camera cannot see into the bins, and a new run may plan the next box into a spot that is already used.
- Boxes that start past the stop position are ignored and can fall off the end of the belt.
- The belt stops with a fault when an **unrecognised object** (for example stacked boxes) comes into the pick zone: remove it, then disable. Not every object is caught ([limits](docs/vision_box_tracking.md#stopping-for-unrecognised-objects-v5c-step-3)).
- **The camera does not see everything.** A tall box hides what is behind it, and small objects can be missed. All rules and limits: [docs/vacuum_mtc.md](docs/vacuum_mtc.md).

## Known problems (simulation)
- **Joint tracking:** an executed motion sometimes stops because a joint falls more than 0.1 rad behind its path (Gazebo controller limit). Seen with `pick_place_all` and with camera picks, also at the camera-pick speed 0.15. Not solved; the limit was not changed.
- **`pick_place_all` is not reliable.** A 3 cm planning gap around other boxes was added after a carried box was recorded hitting its neighbour. In 10 recorded runs with the gap no such push was seen, but only 5 delivered all four boxes (joint tracking; 8 of 10 without the gap). Camera picks with the gap: two sets of 10 passed and one stopped at pick 2 (joint tracking). Whether the gap causes more tracking errors is not known. [Results](docs/vacuum_mtc.md#with-the-3-cm-planning-gap-tested-gazebo-headless-rb3_1200e-2026-11-27)

## Licences and third-party files
- This project is licensed under the [Apache License 2.0](LICENSE).
- `src/rb3_description/meshes/` holds unchanged robot meshes from Rainbow Robotics' `rbpodo_description` ([source](https://github.com/RainbowRobotics/rbpodo_ros2)), under its [Apache License 2.0](src/rb3_description/meshes/LICENSE).
- `rbpodo_ros2` itself is downloaded separately ([Setup](#setup)) and keeps its own licences.

## Documentation
- [Robot description](docs/robot_description.md)
- [Gazebo simulation](docs/gazebo_simulation.md)
- [Stage 1 report](docs/stages/01-description-tf.md)
- [ros2_control](docs/ros2_control.md)
- [MoveIt configuration](docs/moveit_config.md)
- [Placeholder gripper](docs/gripper.md)
- [Kinematics and planning](docs/kinematics_planning.md)
- [MoveIt Task Constructor](docs/mtc.md)
- [Stage 2 report](docs/stages/02-gazebo-sim.md)
- [Stage 3 report](docs/stages/03-ros2-control.md)
- [Stage 4 report](docs/stages/04-moveit-config.md)
- [Stage 5 report](docs/stages/05-kinematics-planning.md)
- [Stage 6 report](docs/stages/06-gripper.md)
- [Stage 7 report](docs/stages/07-mtc.md)
- [Conveyor world (mini production line)](docs/conveyor_world.md)
- [Drawing world (A2 sheet)](docs/drawing_world.md)
- [Warehouse sorting world](docs/warehouse_world.md)
- [Vacuum pick-and-place (MTC)](docs/vacuum_mtc.md)
- [Box measuring and tracking on the conveyor](docs/vision_box_tracking.md)
- [Stage 6b-1 report (tool selector)](docs/stages/06b-tool-selector.md)
- [Hardware bring-up](docs/hardware_bringup.md)
- [Stage 8 report](docs/stages/08-hardware-integration.md)
