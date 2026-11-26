# Box measuring and tracking on the conveyor (`rb3_vision`) - SIMULATION ONLY

Goal: from the overhead depth camera, report each box's ID, size, position, angle, size class and whether it is in the pick zone.

## Decisions
- **Depth image + OpenCV / NumPy.** Flat-topped boxes can be measured directly; no markers, training data or new installs. YOLO (segmentation) only if depth cannot separate touching boxes; check its licence first.
- Any visible, separated box is measured; sizes matching no class are `unknown`. No ArUco (a tracking ID will only follow a box while it is visible).

## Plan (each step needs approval)
| Step | Work | Pass target | State |
|---|---|---|---|
| V1 | Measure still boxes | size within 2 cm, position within 1 cm, angle within 5 deg | done in simulation (see Results) |
| V2 | Moving warehouse belt | all three sizes move steadily; stop and start work | done in simulation ([warehouse_world.md](warehouse_world.md#conveyor-belt)); V1 tests pass on the rollers |
| V3 | Tracking IDs and speed | one ID per box while visible; speed within 0.02 m/s | done in simulation (see Results V3) |
| V4 | Stop in the pick zone, measure again | box stops fully inside; V1 accuracy in 10 runs in a row | not started |

Later, separate tasks: pass the measured pose and size to `vacuum_mtc` (add 2 mm clearance above the belt; only part of the belt is in tool-down reach, so check the pick zone); a package pool so new boxes can be picked with suction.

## Run
```bash
colcon build --packages-up-to rb3_vision && source install/setup.bash
ros2 launch rb3_sim sim.launch.py world:=warehouse          # terminal 1
ros2 launch rb3_vision box_detector.launch.py               # terminal 2
ros2 topic echo /vision/tracked_boxes
ros2 service call /conveyor/set_running std_srvs/srv/SetBool "{data: true}"    # false stops it
```
RViz: add the MarkerArray `/vision/box_markers` and the Image `/vision/debug_image` (fixed frame `link0`).

| Topic | Content |
|---|---|
| `/vision/boxes` | `vision_msgs/Detection3DArray` in `link0`: `bbox` centre, yaw, size (x = longer side, y = shorter, z = height); class in `results[0]`; `score` is the rectangle fill (shape check, not a probability); `id` = tracking ID |
| `/vision/tracked_boxes` | `rb3_vision_msgs/TrackedBoxArray`: `track_id`, the detection, `velocity` (m/s in `link0`), `velocity_valid`, `age` (s), `in_pick_zone`; only boxes seen in this image |
| `/vision/boxes_in_pick_zone` | same, only boxes completely inside the pick zone |
| `/vision/box_markers`, `/vision/debug_image` | for viewing |

Parameters: `rb3_vision/config/box_detector.yaml`. Measuring: `rb3_vision/rb3_vision/box_geometry.py`; tracking: `rb3_vision/rb3_vision/box_tracker.py`. All tracking times are camera image time stamps.

**Tracking:** each box is matched to the nearest track (predicted or last position, within 0.08 m) of similar size (within 0.04 m per side). Velocity is a straight-line fit over the last 1.0 s, so it lags when the belt starts or stops, and `velocity_valid` is false for the first 0.5 s of a track. **While the speed is changing, `velocity_valid` stays true although the value is behind.** A track survives 1.0 s without a detection.

## Limits
- An ID only follows a box while it is visible. After more than 1 s out of sight (or a simulation restart) it gets a new ID; nodes restarting also restart the numbering. Boxes of the same size cannot be recognised again.
- Two similar boxes closer than the matching distance, boxes moved by hand or by the arm, and speeds above the belt's 0.15 m/s are not tested.
- Boxes need a flat top and a gap between them (3 cm tested on generated images). Touching or stacked boxes are not handled: they may be rejected or measured wrongly.
- Boxes cut off by the ends of the searched area are skipped, including any within 1 cm of an end. Measurement noise makes a box close to that limit appear in some frames and not others (seen in Gazebo at 4 mm inside it: 8 of 20 frames). V3 tracking must allow for this.
- A square box has the same shape every 90 deg; a rectangular one every 180 deg.
- The robot arm over the belt has not been tested: it can hide boxes or be mistaken for one.
- The pick zone (x -0.25 to 0.25) is a starting value; arm reach for every box pose in it is not checked.
- Gazebo's camera noise is simple. Accuracy on a real camera needs calibration and its own tests.

## Results (V3)
All **TESTED** in simulation only.

| Check | Result |
|---|---|
| `test_box_tracker` (made-up data: noise, dropouts, stop/start, loss, size change, order, time reset) | 8 of 8 pass |
| `test_box_tracking_sim`, small + medium + large on the belt, 4 passing runs: one continuous run of about 2.9 s | IDs unchanged; worst steady speed error 0.0028 m/s (target 0.02); x position error while moving at most 2.7 mm |
| delay after the belt starts or stops until the speed is within 0.02 m/s (same runs) | at most 0.76 s (the test allows 1.5 s) |
| run, stop, run, stop; stopped speed | IDs unchanged; stopped speed error at most 0.0004 m/s after settling |
| box taken away and put back (4 runs) | new ID, others unchanged |
| belt runs until every box leaves the searched area (3 runs) | one ID per box to the end, nothing reported afterwards |

The first Gazebo run crashed the node: a `numpy.bool_` was put into a message `bool` field. Fixed, with a type check in the unit test.

**Not tested:** other belt speeds, the robot arm over the belt, long occlusions in Gazebo, a real camera.

## Results (V1)
All **TESTED** in simulation only.

| Check | Worst size / position / angle error | Result |
|---|---|---|
| `test_box_geometry` (generated depth images, 40 random poses per size, noise 0.007 m) | 6.9 mm / 1.5 mm / 1.0 deg | pass; 9 of 9 tests, including 3 cm gaps, `unknown` size, guide rails, cut-off box, L-shaped group |
| `test_box_detector_sim` (Gazebo, 4 layouts of the 4 belt packages, every one of 10 frames per layout), 4 passing runs | 9.8 mm / 3.1 mm / 1.1 deg | pass: all 4 boxes in every checked frame, class and pick-zone list correct |
| Detector rate | | 7.4 messages per simulation second in one measurement (limit set to 10) |
| Debug image | | looked at once: all 4 boxes outlined and labelled |

The first Gazebo run failed because of the test setup, not the limits: one layout put a box 4 mm inside the searched area's end limit, and moving boxes one at a time pushed one off the belt. The test now parks all boxes first and checks that each is where the layout says.

**Not tested:** a moving belt, the arm over the belt, touching or stacked boxes, unmatched sizes in Gazebo, a real camera.
