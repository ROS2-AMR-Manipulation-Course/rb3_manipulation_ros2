# Gazebo Harmonic simulation (`rb3_sim`)

Simulation only. The sim description never loads the real `rbpodo_hardware` plugin. Status labels: **TESTED** = run on 2026-11-06, output seen; **UNVERIFIED** = not checked.

## Architecture
```mermaid
flowchart LR
  A[rbpodo_description yaml + meshes] --> B[rb3_sim urdf/rb3_1200e_sim.urdf.xacro]
  B --> C[robot_state_publisher]
  C -->|/robot_description| D[ros_gz_sim create]
  W[worlds/rb3_empty.sdf] --> G[gz sim Harmonic 8.15]
  D --> G
  G -- gz_ros2_control plugin --> CM[controller_manager]
  CM --> JSB[joint_state_broadcaster] --> JS[/joint_states/]
  CM --> JTC[joint_trajectory_controller, holds pose]
  G -- ros_gz_bridge --> CLK[/clock/]
```

## Package layout
```
src/rb3_sim/
├── urdf/rb3_1200e_sim.urdf.xacro   sim description (world mount, gz ros2_control block)
├── config/sim_controllers.yaml     joint_state_broadcaster + joint_trajectory_controller (100 Hz)
├── worlds/rb3_empty.sdf            ground plane, sun, 1 ms physics step
├── worlds/rb3_pick_place.sdf       table, storage box, red/blue/yellow cubes
├── launch/sim.launch.py            all worlds; see "Choosing a world"
└── test/                           headless launch tests (empty world, pick-and-place world)
```

## Run
```bash
source /opt/ros/jazzy/setup.bash          # clean shell: no other workspaces
cd ~/work_ros2/rb3_manipulation_ws
colcon build --packages-up-to rb3_sim && source install/setup.bash
ros2 launch rb3_sim sim.launch.py                    # Gazebo GUI, empty world
ros2 launch rb3_sim sim.launch.py headless:=true     # gz server only, no window
```
Expected: `ros2 control list_controllers` shows `joint_state_broadcaster` and `joint_trajectory_controller` active; `/joint_states` lists six joints near 0; `ros2 run tf2_ros tf2_echo link0 tcp` gives `[0.000, -0.207, 1.369]`.

Test: `colcon test --packages-select rb3_sim --event-handlers console_direct+` (about 2 minutes).

## Choosing a world
```bash
ros2 launch rb3_sim sim.launch.py world:=warehouse
ros2 launch rb3_sim sim.launch.py world:=conveyor headless:=true interval:=4.0
```
Presets are in `src/rb3_sim/config/worlds.yaml`:

| `world` | Default tool | Robot height (m) | Extras |
|---|---|---|---|
| `empty` (default) | auto | 0 | none |
| `pick_place` | auto | 0 | cube suction (runs only with `tool:=vacuum`) |
| `conveyor` | vacuum | 0 | carton spawner (`spawn_packages`, `interval`) |
| `drawing` | marker | 0 | none |
| `warehouse` | vacuum | 0.20 | RGB-D camera (`camera`); package suction with `suction:=true` |

- Any argument you pass (`tool`, `spawn_z`, `suction`, `suction_objects`, `camera`, ...) overrides the preset.
- `world:=` also takes an SDF file name from `worlds/` or a full path. The Gazebo world name is read from the file. A file whose world name matches a preset gets that preset's defaults; any other file gets no extras.
- Suction uses the real `spawn_z` as its height offset. The MoveIt scene in `config/warehouse_scene.yaml` is generated for 0.20 m and does not follow it.
- The `warehouse` belt starts stopped; start and stop it with `/conveyor/set_running` ([warehouse_world.md](warehouse_world.md#conveyor-belt)). The `conveyor` world's belt runs by itself.
- `conveyor.launch.py`, `drawing.launch.py` and `warehouse.launch.py` are short forms of `sim.launch.py world:=...`.
- With `rb3_moveit_config sim_moveit.launch.py`, its own `tool` argument (default `two_finger`) overrides the preset: pass `tool:=` explicitly.
- To add a world: put the SDF in `worlds/` and add a preset.

## Design decisions and findings
1. **Differences from upstream** (everything else is read from upstream `joint.yaml`/`link.yaml`/meshes; comparison TESTED: joints, axes, origins, limits, meshes and masses are identical):
   - **Joint effort limit = 500 N·m (sim-only override, arg `sim_effort_limit`).** Upstream has effort 10 for every joint. In Gazebo the position hold is a velocity command capped by the effort limit, so with 10 N·m the arm collapsed onto the ground plane (observed: shoulder 1.68 rad, TCP z 0.04 m). 500 is not a manufacturer value; real torque limits are set by the robot controller. The upstream value of 10 looks like a placeholder (UNVERIFIED).
   - **`base_mount` link (placeholder, mass 1 kg).** sdformat drops a massless link attached to `world`, and upstream `link0` has no inertial, so a `world -> base_mount -> link0` fixed chain is used. `base_mount` is rigidly fixed to the world, so its inertia has no dynamic effect. It is not manufacturer data.
2. **No pausing at startup.** Starting the world paused makes controller activation time out (activation needs sim update cycles), so the world runs from the start. `gz_ros2_control`'s `hold_joints` (default true) holds unclaimed joints until the controller activates.
3. `gz sim` is started directly from the launch file with 20 s SIGTERM/SIGKILL timeouts, because Gazebo with `gz_ros2_control` can take longer than the default 5 s to stop, which left an orphan process in tests.
4. The `tcp` link is lumped into `link6` inside Gazebo (massless). It still exists in ROS TF via `robot_state_publisher`.
5. Controllers are minimal (hold + joint states). Tuning, trajectory tests and the hardware controller file belong to Stage 3.

## Pick-and-place world (`worlds/rb3_pick_place.sdf`)
Run with the Gazebo window:
```bash
ros2 launch rb3_sim sim.launch.py world:=rb3_pick_place.sdf
```
`headless` now defaults to `false` (GUI). Add `headless:=true` for the server only. See "Choosing a world" above; the default is `empty`.

**All sizes and poses are placeholders chosen for simulation, not measured values.** Frame: `world` = robot base (`link0`) at the origin, robot on the floor. Re-use these numbers for the MoveIt planning scene and MTC tasks (Stage 7), and update them together.

| Object | Pose (x, y, z of the frame origin, m) | Size (m) | Notes |
|--------|---------------------------------------|----------|-------|
| `table` | (0.60, 0, 0) | top 0.8 (x) x 1.0 (y) x 0.04; 4 legs 0.05 x 0.05 | top surface z = 0.40, static, friction mu 1.0 |
| `storage_box` | (0.70, 0, 0.40) | inner 0.20 (x) x 0.15 (y); walls 0.01; wall height 0.08 above a 0.01 floor | open top, static, on the table |
| `cube_red` | (0.45, -0.20, 0.4255) | 0.05 cube, 0.1 kg | dynamic, mu 1.0 |
| `cube_blue` | (0.45, 0.00, 0.4255) | 0.05 cube, 0.1 kg | dynamic, mu 1.0 |
| `cube_yellow` | (0.45, 0.20, 0.4255) | 0.05 cube, 0.1 kg | dynamic, mu 1.0 |

Cube size depends on the gripper stroke, which is still unknown (Stage 6).

Reachability (geometric sanity check only): distances from the shoulder axis (0, 0, 0.1692) are 0.52-0.56 m for the cubes, 0.74 m to the box floor and 0.87 m to the top of the far box wall. A loose upper bound from the URDF joint offsets is 1.447 m (sum of origin vector lengths, not a datasheet reach). All objects are inside it. **UNVERIFIED** until a real IK test in Stage 5.

| Test | Result | Status |
|------|--------|--------|
| `gz sdf -k` on the world | Valid | TESTED |
| Cubes at rest on the table | z = 0.425 m; movement 0.0 m over 20-30 s (2 runs + launch test) | TESTED |
| Robot hold in this world | joint drift about 1e-12 rad over 30 s; controllers active | TESTED |
| Real-time factor, headless | 1.000 | TESTED |
| Launch tests (empty world and pick-and-place world), orphans after | 2/2 pass, none | TESTED |
| Gazebo GUI showing the table and cubes | not checked by Claude | UNVERIFIED |
| Grasping a cube (needs the gripper) | not possible yet | UNVERIFIED |

## Test results
| Test | Result | Status |
|------|--------|--------|
| `check_urdf`, `gz sdf -k` on sim URDF | Valid | TESTED |
| Controllers active, 6 joints in `/joint_states`, TCP at zero pose | as expected | TESTED |
| Max joint drift over 30 s (launch test) | 2.6e-05 to 2.9e-05 rad (limit 1e-3), two runs | TESTED |
| Real-time factor, headless | 0.999 (10 s window); `/clock` about 1000 Hz | TESTED |
| Two consecutive launch tests, clean shutdown | passed, no orphan processes | TESTED |
| Gazebo log | no errors; only startup warnings (resource manager init, executor, update-period notice) | TESTED |
| Gazebo GUI (`headless:=false`) | not run (headless only, by decision) | UNVERIFIED |
| Gravity sag with a payload, behavior at other poses | not tested | UNVERIFIED |
| Effort/inertia realism versus the real robot | no manufacturer data | UNVERIFIED |

## Troubleshooting
| Symptom | Cause | Fix |
|---------|-------|-----|
| Arm falls to the floor | effort limit too low (upstream is 10) | keep `sim_effort_limit` high; verify the sim xacro is used |
| `Switch controller timed out` | world paused, or sim not stepping | run unpaused (default) |
| `A model must have at least one link` / link0 missing in SDF | massless link on `world` | keep the `base_mount` chain |
| Meshes not found in Gazebo | `GZ_SIM_RESOURCE_PATH` not set | use the launch file (sets it to the install share directory) |
| Orphan `gz sim` / `ruby` process | forced shutdown | find it with `ps -eo pid,comm,args \| grep ruby` and `kill <pid>` |
| `/joint_states` header `frame_id: base_link` | cosmetic, set by the plugin | ignore |
