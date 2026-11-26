# rb3_hardware

ros2_control `SystemInterface` plugin for the RB3-1200 plus a guarded launch file.
Structure follows `rbpodo_ros2/rbpodo_hardware` (derived from it; upstream is left unmodified).

- Plugin: `rb3_hardware/RB3HardwareInterface` (`rb3_hardware.xml`). Needs the rbpodo SDK (`CMAKE_PREFIX_PATH=$HOME/rbpodo_install`).
- Differences from upstream: speed bar is a parameter (default 0.1) instead of forced 1.0; lost connection or state older than 0.5 s makes `read()`/`write()` return ERROR (one best-effort `move_stop`).
- Launch: `ros2 launch rb3_hardware hardware.launch.py robot_ip:=<IP> ...` - guards and bring-up in `docs/hardware_bringup.md` of the workspace.

Acknowledgement: derived from rbpodo_hardware, which references franka_hardware.
