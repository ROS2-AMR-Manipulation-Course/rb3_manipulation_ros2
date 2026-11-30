# Project status by stage

| Stage | Topic | Status |
|-------|-------|--------|
| 1 | Robot description and TF (`rb3_1200e`) | done; core checks tested, RViz visual check and manufacturer limits pending. [Report](stages/01-description-tf.md) |
| 2 | Gazebo Harmonic + pick-and-place world | done; tested headless (you confirmed the GUI shows the robot). [Report](stages/02-gazebo-sim.md) |
| 3 | ros2_control (fake + sim) | done; fake and Gazebo tested, hardware config written but not run. [Report](stages/03-ros2-control.md) |
| 4 | MoveIt 2 configuration (fake + Gazebo) | done; planning and execution tested, RViz panel not seen. [Report](stages/04-moveit-config.md) |
| 5 | Kinematics and planning | done (fake + Gazebo); KDL kept over pick_ik. [Report](stages/05-kinematics-planning.md) |
| 6 | Parallel gripper | done with a **PLACEHOLDER** gripper (simulation only; real gripper unknown). [Report](stages/06-gripper.md) |
| 6b | Tool selector: two-finger, vacuum, marker | 6b-1 and 6b-2 done (placeholder tools; vacuum suction in Gazebo tested, MTC not extended). 6b-3 marker strokes not started. [Report](stages/06b-tool-selector.md) |
| 6c | Mini production line (Gazebo conveyor world) | 6c-1 done: roller conveyor, cartons, bin; no picking yet. [Doc](conveyor_world.md) |
| 6d | Drawing world (table, board, A2 sheet) | done: world + marker tool in Gazebo; centre reach tested, full-sheet reach with collisions not reliable. [Doc](drawing_world.md) |
| 6e | Warehouse sorting cell (Gazebo world, both arms) | done: now part of `rb3_sim`. [Doc](warehouse_world.md) |
| 6f | Vacuum pick-and-place with MTC in the warehouse | belt to zones A/B/C in Gazebo with both arms, placeholder suction; plan-only test on fake hardware. Now part of `rb3_mtc`. [Doc](vacuum_mtc.md) |
| Vision V1-V5b | Camera picking from the conveyor (warehouse cell, vacuum tool) | **simulation only.** Boxes measured and tracked with the depth camera, belt stopped in the pick zone, one box picked per run using the camera data (`rb3_1200e`, headless Gazebo: 2 x 10 picks in a row delivered at commit `ae72735`; with the later 3 cm planning gap, see Known problems). A software stop for the simulated cell exists; it is **not** an emergency stop. The automatic cycle (V5c) is **not built**. [Camera](vision_box_tracking.md), [picking](vacuum_mtc.md) |
| 7 | MoveIt Task Constructor | 7a-7e done (home, pick, place, pick-and-place, 3-cube sequence executed in Gazebo) |
| 8 | Ethernet hardware integration | done, build and fake tests only; never run on a robot. [Report](stages/08-hardware-integration.md) |
| 9 | Real-robot testing | not started |
| 10 | Pick-and-place on the real robot | not started (simulation picking: stages 6f, 7 and Vision above) |
| 11 | Documentation | ongoing |
