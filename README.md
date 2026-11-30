# RB3-1200 Manipulation ROS 2

*Simulation workspace for a Rainbow Robotics RB3-1200 arm: Gazebo Harmonic, ros2_control, MoveIt 2, MoveIt Task Constructor and camera-based picking.*

**[Demos](#demo-videos) | [Requirements](#requirements) | [Packages](#packages) | [Build](#build) | [Quick start](#quick-start) | [Workflow](#workflow) | [Troubleshooting](#troubleshooting)**

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-blue)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange)
![MoveIt](https://img.shields.io/badge/MoveIt%202-MTC-green)
![License](https://img.shields.io/badge/License-Apache%202.0-blue)

<p align="center">
  <img src="docs/images/warehouse_isometric.png" alt="RB3-1200 warehouse sorting cell in Gazebo" width="80%">
</p>

---

**An RB3-1200 manipulation stack, developed in simulation: plan motions with MoveIt 2, pick and place cubes with MoveIt Task Constructor, and sort conveyor boxes with a depth camera and a vacuum tool.** The gripper and vacuum tool are placeholders, not real products.

> [!WARNING]
> This project targets a physical industrial robot. Everything shown here is simulation or fake hardware, and the code has never run on a real robot. Do not run the real driver (`use_fake_hardware:=false` with a robot IP) without a supervised, approved procedure. Never bypass the emergency stop.

## It does things

| ![MoveIt in Gazebo and RViz](docs/images/rb3_1200_rviz.png) | ![Pick-and-place world](docs/images/pick_place_world.png) |
|:---:|:---:|
| **MoveIt 2: Gazebo and RViz** | **Pick-and-place world with ArUco cubes** |
| ![Warehouse sorting cell](docs/images/package_conveyor_world.png) | ![Robot and conveyor](docs/images/warehouse_robot_conveyor.png) |
| **Warehouse sorting cell** | **Vacuum tool beside the conveyor** |
| ![Sorting stations](docs/images/warehouse_stations.png) | ![Top view of the cell](docs/images/warehouse_top.png) |
| **Sorting stations A to D** | **Cell layout from above** |

### Demo videos

Click a preview to open the full recording. All three are Gazebo simulation. The previews are sped up.

**1. MoveIt 2 motion planning**: goals set in RViz, executed in Gazebo (preview 3x, [video, 37 s](docs/videos/rb3_moveit_planning.mp4))

[![MoveIt 2 motion planning](docs/images/gifs/rb3_moveit_planning.gif)](docs/videos/rb3_moveit_planning.mp4)

**2. Cube pick-and-place with MTC and ArUco**: cube poses measured from the camera, placed with the two-finger gripper (preview 6x, [video, 87 s](docs/videos/rb3_mtc_cube.mp4))

[![MTC cube pick-and-place](docs/images/gifs/rb3_mtc_cube.gif)](docs/videos/rb3_mtc_cube.mp4)

**3. Conveyor box sorting with a vacuum tool**: depth camera, belt stop and MTC (preview 4x, on top of the parts of the recording marked "3x Speed"; [video, 52 s](docs/videos/rb3_vacuum_mtc.mp4))

[![Vacuum box sorting](docs/images/gifs/rb3_vacuum_mtc.gif)](docs/videos/rb3_vacuum_mtc.mp4)

## Contents

- [It does things](#it-does-things)
- [Requirements](#requirements)
- [Packages](#packages)
- [Build](#build)
- [Quick start](#quick-start)
- [Workflow](#workflow)
- [Robot summary](#robot-summary)
- [Repository layout](#repository-layout)
- [Status and roadmap](#status-and-roadmap)
- [Known problems](#known-problems-simulation)
- [Troubleshooting](#troubleshooting)
- [Documentation](#documentation)
- [License](#license)

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- MoveIt 2 and MoveIt Task Constructor (installed through `rosdep`, see [Build](#build))

This workspace has been built and tested on one computer only.

## Packages

| Package | Purpose |
|---|---|
| `rb3_description` | URDF/Xacro and meshes (`rb3_1200e`, `rb3_1200e_u`), RViz display |
| `rb3_sim` | Gazebo Harmonic simulation and worlds |
| `rb3_control` | Controller configs, fake-hardware launch, trajectory tests |
| `rb3_gripper` | **Placeholder** tools (parallel gripper and others) |
| `rb3_moveit_config` | MoveIt 2 configuration for fake hardware and Gazebo |
| `rb3_mtc` | MoveIt Task Constructor tasks: gripper and vacuum pick-and-place |
| `rb3_aruco` | ArUco marker detection for cube picking |
| `rb3_vision` | Box measuring and tracking from the depth camera, stops the simulated belt |
| `rb3_vision_msgs` | Messages for tracked boxes |
| `rb3_hardware` | Hardware interface with safety changes. Needs the rbpodo SDK, never run on a robot |

The official [`rbpodo_ros2`](https://github.com/RainbowRobotics/rbpodo_ros2) packages are downloaded separately.

## Build

**1. Get the code.** This workspace was made with `rbpodo_ros2` commit `5e8294a`:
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
colcon build --packages-up-to rb3_mtc rb3_vision rb3_aruco
source install/setup.bash
```

## Quick start

In each new terminal, run `source install/setup.bash` from the workspace folder.
```bash
# Gazebo + MoveIt 2 + RViz
ros2 launch rb3_moveit_config sim_moveit.launch.py
```
In the RViz MotionPlanning panel (group `arm`), drag the interactive marker, then press **Plan & Execute**.

## Workflow

### 1. View the robot
```bash
ros2 launch rb3_description display.launch.py
```

### 2. Simulate
```bash
ros2 launch rb3_sim sim.launch.py world:=pick_place          # add headless:=true for no window
```
| Argument | Default | Description |
|---|---|---|
| `world` | `empty` | `empty`, `pick_place`, `conveyor`, `drawing`, `warehouse` ([details](docs/gazebo_simulation.md#choosing-a-world)) |
| `headless` | `false` | `true` runs the Gazebo server only |
| `model_id` | `rb3_1200e` | Robot model from `rb3_description/robots` |

### 3. Plan motions with MoveIt 2
```bash
ros2 launch rb3_moveit_config demo.launch.py                 # fake hardware + RViz
ros2 launch rb3_moveit_config sim_moveit.launch.py           # Gazebo + RViz
```
Details: [docs/moveit_config.md](docs/moveit_config.md).

### 4. Pick and place cubes (MTC)
```bash
# terminal 1: Gazebo, MoveIt, simulated camera and ArUco detector
ros2 launch rb3_aruco pick_with_vision.launch.py
# terminal 2: plan with measured cube poses (plan only)
ros2 launch rb3_mtc mtc.launch.py task:=pick_place target_object:=red_cube use_sim_time:=true perception:=true
```
Planning is the default. To execute in simulation, pass an overrides file with `execute: true`: see [docs/mtc.md](docs/mtc.md).

### 5. Sort conveyor boxes with the camera
The overhead camera measures a box, the belt stops it in the pick zone, and the vacuum arm takes it to the bin for its size (small A, medium B, large C). **Gazebo only. Never use this with the real robot or conveyor: it is not a safety function.** You give the start and pick commands yourself; there is no automatic cycle yet.

Build first ([Build](#build)), and again after pulling changes. In **each** new terminal run `source install/setup.bash` from the workspace folder, then:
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

## Robot summary

Values come from the upstream `rbpodo_description` and have **not** been checked against the manufacturer's manual. Do not use them for hardware.

| Parameter | Value |
|---|---|
| Model | `rb3_1200e` (default), `rb3_1200e_u` |
| Joints | 6 revolute: `base`, `shoulder`, `elbow`, `wrist1`, `wrist2`, `wrist3` |
| Joint limits | ±3.14 rad, 3.14 rad/s |
| Planning group | `arm` |
| TF chain | `link0` → `link1` … `link6` → `tcp`, plus the tool frames |

| ![rb3_1200e](docs/images/rb3_1200e.png) | ![rb3_1200e_u](docs/images/rb3_1200e_u.png) |
|:---:|:---:|
| **`rb3_1200e`** | **`rb3_1200e_u`** |

More: [docs/robot_description.md](docs/robot_description.md).

## Repository layout
```text
rb3_manipulation_ws/
├── src/
│   ├── rbpodo_ros2/          # official packages, downloaded separately
│   └── rb3_*/                # this project's packages (see Packages)
├── docs/
│   ├── images/               # screenshots and GIF previews
│   ├── videos/               # demo recordings
│   └── stages/               # per-stage reports
├── LICENSE
└── README.md
```

## Status and roadmap

Working in simulation: robot description, Gazebo worlds, ros2_control, MoveIt 2, MTC pick-and-place, and camera-based box picking (one box per run).

Not done yet:
- [ ] Automatic sorting cycle (V5c)
- [ ] Marker drawing strokes (6b-3)
- [ ] Real gripper and measured tool centre point
- [ ] Real-robot testing and pick-and-place (stages 9 and 10)

Test results and limits for each stage: [docs/status.md](docs/status.md).

## Known problems (simulation)

- **Joint tracking:** an executed motion sometimes stops because a joint falls more than 0.1 rad behind its path (Gazebo controller limit). Seen with `pick_place_all` and with camera picks, also at the camera-pick speed 0.15. Not solved; the limit was not changed.
- **`pick_place_all` is not reliable.** A 3 cm planning gap around other boxes was added after a carried box was recorded hitting its neighbour. In 10 recorded runs with the gap no such push was seen, but only 5 delivered all four boxes (joint tracking; 8 of 10 without the gap). Camera picks with the gap: two sets of 10 passed and one stopped at pick 2 (joint tracking). Whether the gap causes more tracking errors is not known. [Results](docs/vacuum_mtc.md#with-the-3-cm-planning-gap-tested-gazebo-headless-rb3_1200e-2026-11-27)

## Troubleshooting

| Problem | Fix |
|---|---|
| Build or launch picks up the wrong packages | Use a new shell with only ROS Jazzy and this workspace sourced |
| `rbpodo_description` not found | Download `rbpodo_ros2` into `src/` ([Build](#build)) |
| `rb3_hardware` fails to build | It needs the rbpodo SDK. Simulation does not need this package |
| MTC prints a result but the arm does not move | Plan-only is the default. See step 4 or 5 in [Workflow](#workflow) for execution |
| Motion stops part way in Gazebo | See [Known problems](#known-problems-simulation) |

## Documentation

- [Status by stage](docs/status.md)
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

## License

- This project is licensed under the [Apache License 2.0](LICENSE).
- `src/rb3_description/meshes/` holds unchanged robot meshes from Rainbow Robotics' `rbpodo_description` ([source](https://github.com/RainbowRobotics/rbpodo_ros2)), under its [Apache License 2.0](src/rb3_description/meshes/LICENSE).
- `rbpodo_ros2` itself is downloaded separately ([Build](#build)) and keeps its own licences.
