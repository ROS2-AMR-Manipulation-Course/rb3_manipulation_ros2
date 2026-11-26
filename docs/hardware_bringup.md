# RB3-1200 hardware bring-up (rb3_hardware)

**Status: written, NOT run on any robot. SDK and `rbpodo_hardware` now build (Stage 8b, TESTED: build only) with driver safety changes, which are part of the `rb3_hardware` source (`src/rb3_hardware/src/`; details in the [Stage 8 report](stages/08-hardware-integration.md)).**
Claude never runs the hardware commands below. You run them, e-stop in reach.

## Package
`src/rb3_hardware`: one launch file, `hardware.launch.py`. It reuses `rb3_description` (xacro) and `rb3_control/config/controllers_hw.yaml` (real) or `controllers_fake.yaml` (fake).

## Guards
| Rule | Behaviour |
|---|---|
| `robot_ip` | required, no default, must be IPv4 |
| `confirm_hardware:=true` | required unless `use_fake_hardware:=true` |
| `cb_simulation` | defaults to `true` (control-box simulation). `false` = REAL robot |
| `speed_scaling` | must be <= 0.1 unless `allow_high_speed:=true`; passed to the driver as `speed_bar` (default 0.1) and set on the control box at connection. UNVERIFIED on a robot. |
| `use_fake_hardware:=true` | mock_components, no network |

## Test without a robot (TESTED)
```bash
ros2 launch rb3_hardware hardware.launch.py robot_ip:=192.168.0.10 use_fake_hardware:=true
colcon test --packages-select rb3_hardware
```

## Before any real run (you)
1. Gate 0 checklist in the skill's `references/safety.md`.
2. Build with `CMAKE_PREFIX_PATH=$HOME/rbpodo_install:$CMAKE_PREFIX_PATH colcon build --packages-up-to rb3_hardware` (SDK installed to `~/rbpodo_install`, no sudo).
3. NIC `enp5s0` up on the controller's subnet; `ping` the controller. Read-only first.
4. Control-box simulation first (confirm on the pendant that no arm motion occurs):
   `ros2 launch rb3_hardware hardware.launch.py robot_ip:=<IP> confirm_hardware:=true`
5. Real robot only after your explicit decision: add `cb_simulation:=false`. Start with rung 1 of the test ladder (read joint states, compare with the pendant).

## Unknowns
Firmware/SDK compatibility, `robot_state` meanings, servo parameters, gripper path. See the investigation doc.
