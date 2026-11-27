# RB3-1200 manipulation workspace

ROS 2 Jazzy workspace for a Rainbow Robotics RB3-1200 arm with a parallel gripper (Gazebo Harmonic, ros2_control, MoveIt 2, MoveIt Task Constructor). Development is guided by the Claude Code skill `/rb3-manipulation-engineer` (`.claude/skills/rb3-manipulation-engineer/`).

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
| 7 | MoveIt Task Constructor | 7a-7e done (home, pick, place, pick-and-place, 3-cube sequence executed in Gazebo) |
| 8 | Ethernet hardware integration | done, build and fake tests only; never run on a robot. [Report](docs/stages/08-hardware-integration.md) |
| 9 | Real-robot testing | not started |
| 10 | Pick-and-place | not started |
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
├── docs/              project documentation
└── .claude/skills/    rb3-manipulation-engineer skill
```

## Quick start
Use a shell with only ROS Jazzy sourced (no other workspaces).
```bash
source /opt/ros/jazzy/setup.bash
cd ~/work_ros2/rb3_manipulation_ws
colcon build --packages-select rbpodo_description
source install/setup.bash
```
Display the robot:
```bash
colcon build --packages-select rb3_description && source install/setup.bash
ros2 launch rb3_description display.launch.py
```
Simulate (headless): `colcon build --packages-up-to rb3_sim && source install/setup.bash && ros2 launch rb3_sim sim.launch.py`

Choose a test world with `world:=empty|pick_place|conveyor|drawing|warehouse` ([details](docs/gazebo_simulation.md#choosing-a-world)).

See [docs/robot_description.md](docs/robot_description.md) for validation commands.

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
