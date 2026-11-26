# ros2_control (`rb3_control`, plus `rb3_sim` config)

Status labels: **TESTED** = run on 2026-11-06, output seen. **UNVERIFIED** = not checked. Nothing here was run on the real robot.

## Targets and configs
| Target | Description | Controller config | Launch | Update rate |
|--------|-------------|-------------------|--------|-------------|
| fake | upstream `rb3_1200e.urdf.xacro use_fake_hardware:=true` (`mock_components/GenericSystem`) | `rb3_control/config/controllers_fake.yaml` | `ros2 launch rb3_control fake.launch.py` | 100 Hz |
| sim | `rb3_sim/urdf/rb3_1200e_sim.urdf.xacro` (Gazebo) | `rb3_sim/config/sim_controllers.yaml` | `ros2 launch rb3_sim sim.launch.py` | 100 Hz |
| hardware | upstream xacro with the `rbpodo_hardware` plugin | `rb3_control/config/controllers_hw.yaml` | **none yet** (deferred to Stage 8; driver cannot be built without the `rbpodo` SDK) | 30 Hz (upstream) |

`fake.launch.py` hard-wires `use_fake_hardware:=true`, so it can never load the real driver. The hardware config is written but **never launched or tested**; every value in it is upstream's or flagged for review.

```mermaid
flowchart LR
  subgraph fake
    M[mock_components] --- CMf[controller_manager]
  end
  subgraph sim
    G[GazeboSimSystem] --- CMs[controller_manager]
  end
  subgraph hw[hardware - config only]
    H[RBPodoHardwareInterface] --- CMh[controller_manager]
  end
  CMf & CMs & CMh --> JSB[joint_state_broadcaster] --> JS[/joint_states/]
  CMf & CMs & CMh --> JTC[joint_trajectory_controller] --> A[/joint_trajectory_controller/follow_joint_trajectory/]
```

Same controller names and action name on every target, so MoveIt (Stage 4) works unchanged.

## Interfaces per target
| | fake | sim | hardware (from driver source, not run) |
|---|------|-----|-----------------------------------------|
| Command interfaces | position, velocity, effort (JTC claims position) | position | position, velocity, effort, Cartesian pose/velocity; **only one family active at a time** |
| State interfaces | position, effort | position, velocity | position, effort (**no velocity**) |
| JTC `state_interfaces` | `[position]` | `[position, velocity]` | `[position]` |
| `enforce_command_limits` | true | true | true (my addition, flagged; upstream has it off) |
| `open_loop_control` | false (default) | false | true (upstream, hides tracking error, needs review) |
| Do not also spawn | - | - | upstream `position_controllers` (conflicts with JTC) |

Joints: `base, shoulder, elbow, wrist1, wrist2, wrist3`. Tolerances (all targets except hardware): per joint trajectory 0.1 rad, goal 0.02 rad, `goal_time` 1.0 s, `stopped_velocity_tolerance` 0.02. These are **test-policy values, not manufacturer values**.

## Run
```bash
source /opt/ros/jazzy/setup.bash          # clean shell, no other workspaces
cd ~/work_ros2/rb3_manipulation_ws
colcon build --packages-select rbpodo_description rb3_description rb3_sim rb3_control
source install/setup.bash
ros2 launch rb3_control fake.launch.py                # add rviz:=true for RViz
ros2 control list_controllers                         # expect: both active
ros2 control list_hardware_interfaces
colcon test --packages-select rb3_control --event-handlers console_direct+   # ~3 minutes, fake + Gazebo
```
Send a goal by hand (small move, fake or sim only):
```bash
ros2 action send_goal /joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
 "{trajectory: {joint_names: [base, shoulder, elbow, wrist1, wrist2, wrist3], points: [{positions: [0, 0.3, 0, 0.2, 0, 0], time_from_start: {sec: 3}}]}}"
```

## Findings (what the tests showed)
1. **Nothing enforces the URDF joint limits by default.** With upstream defaults, a `base = 4.0 rad` goal (limit 3.14) was accepted and "reached" (state 3.98 rad) on fake hardware. Setting `enforce_command_limits: true` on the controller manager clamps commands to the URDF limits (peak stayed at 3.14 rad).
2. **Clamping alone still reports success.** Without goal/trajectory tolerances the action returns SUCCEEDED even when the target was not reached. With tolerances, the 4.0 rad goal aborts with `PATH_TOLERANCE_VIOLATED` (-4).
3. **A goal containing NaN is accepted and reported as SUCCEEDED, but the robot does not move** (limit enforcement on). The controller does not reject it. Callers must validate with `isfinite` before sending; MoveIt plans do not contain NaN.
4. Malformed goals (missing joints, wrong joint name, empty, non-monotonic times) are **rejected** by the action server.
5. **Gazebo position hold lags the setpoint.** The plugin's `position_proportional_gain` defaults to 0.1, giving a time constant of about 0.1 s at 100 Hz, so lag is roughly speed x 0.1 s. A fast goal (4.0 rad in 3 s, about 1.3 rad/s) exceeded the 0.1 rad trajectory tolerance after 0.15 rad and aborted. Slow moves track well (max error 9e-3 rad for a 0.3 rad / 3 s move). If faster sim motions are needed, raise the gain (docs: keep below 1) and re-test.
6. The `joint_trajectory_controller` JTC `state_publish_rate` and Gazebo/`ros2_control_node` warnings (FIFO scheduling not permitted, update-period notice, `pal_statistics` message at shutdown) are harmless here.
7. The URDF velocity limit (3.14 rad/s) is also enforced by the controller manager once limit enforcement is on.

## Tests (`rb3_control/test`, shared checks run on fake and Gazebo)
| Test | fake | sim |
|------|------|-----|
| 01 valid 3 s trajectory: SUCCEEDED, final error, tracking error | final error 0, max tracking 1.5e-05 rad | final 4.6e-05 rad, max tracking 9.0e-03 rad |
| 02 hold at a non-zero pose | drift 0 over 10 s | drift 3.7e-11 rad over 30 s |
| 03 malformed goals rejected (4 cases) | pass | pass |
| 04 4.0 rad goal: reaches the limit, never exceeds it, not reported as success | peak 3.140 rad, error -4 | peak 3.139 rad, error -4 |
| 05 NaN goal: robot does not move | pass (accepted, SUCCEEDED, no motion) | pass (same) |
| 06 preemption: old goal aborted, new goal succeeds | pass | pass |
| 07 cancel: status CANCELED, motion stops | pass | pass |
All **TESTED**. Fake results prove controller logic only (mock components track perfectly). `rb3_sim` launch tests still pass with the new config. No orphan processes after the runs.

## Not verified
- Anything on the real robot (driver behavior, 30 Hz operation, `open_loop_control`, mode switching, limit clamping on the real interface).
- The `rviz:=true` option: the node starts and finds its config, but I could only run it offscreen (no GL window), so rendering is unchecked. The same RViz config worked in `rb3_description`.
- The ±3.14 rad limits and 3.14 rad/s velocity limit themselves (from upstream yaml, not the datasheet).

## Troubleshooting
| Symptom | Cause | Fix |
|---------|-------|-----|
| Controller stuck `inactive` | command interface not available or already claimed | `ros2 control list_hardware_interfaces` |
| Goal rejected: "Joints on incoming trajectory don't match" | partial or misspelled joint list | send all 6 joints in order |
| Goal aborts early in sim (error -4) | speed too high for Gazebo hold lag | slow the goal or raise `position_proportional_gain` |
| Goal "succeeds" but arm barely moved | no tolerances configured | keep the `constraints` block |
| `Command of at least one joint is out of limits` | clamping is working | expected for out-of-limit goals |
