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
| V4 | Stop in the pick zone, measure again | box stops fully inside; V1 accuracy in 10 runs in a row | done in simulation (see Results V4) |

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
| `/vision/tracked_boxes` | `rb3_vision_msgs/TrackedBoxArray`: `track_id`, the detection, `velocity` (m/s in `link0`), `velocity_valid`, `age` (s), `in_pick_zone`; only boxes seen in this image. `cut_off`: bounds of partly seen objects; `unrecognised`: bounds of other things that are not one box |
| `/vision/boxes_in_pick_zone` | same, only boxes completely inside the pick zone |
| `/vision/box_markers`, `/vision/debug_image` | for viewing |

Parameters: `rb3_vision/config/box_detector.yaml`. Measuring: `rb3_vision/rb3_vision/box_geometry.py`; tracking: `rb3_vision/rb3_vision/box_tracker.py`. All tracking times are camera image time stamps.

**Tracking:** each box is matched to the nearest track (predicted or last position, within 0.08 m) of similar size (within 0.04 m per side). Velocity is a straight-line fit over the last 1.0 s, so it lags when the belt starts or stops, and `velocity_valid` is false for the first 0.5 s of a track. **While the speed is changing, `velocity_valid` stays true although the value is behind.** A track survives 1.0 s without a detection.

## Stop in the pick zone (V4)
```bash
ros2 launch rb3_sim sim.launch.py world:=warehouse          # terminal 1
ros2 launch rb3_vision pick_zone.launch.py                  # terminal 2: detector + stopper (not box_detector.launch.py as well)
ros2 service call /pick_zone/set_enabled std_srvs/srv/SetBool "{data: true}"     # terminal 3: belt starts
ros2 topic echo /pick_zone/state --qos-durability transient_local
ros2 topic echo /pick_zone/box --qos-durability transient_local
ros2 service call /pick_zone/continue std_srvs/srv/Trigger                       # after a held box: run on
ros2 service call /pick_zone/set_enabled std_srvs/srv/SetBool "{data: false}"    # stop belt; clears a fault
```
Nothing moves until the stopper is enabled. It commands only the conveyor, never a robot.

**It is not a safety function.** If the stopper process dies or hangs, nothing else stops the belt.

How it works (`rb3_vision/rb3_vision/zone_stopper.py`, parameters in `box_detector.yaml` under `pick_zone_stopper`):
1. `running`: takes the foremost box that lies completely inside the zone along x and stops the belt when the box will reach x = 0 (speed x 0.15 s ahead).
2. `stopping`: ignores readings for 1.0 s (the speed estimate lags), then needs 5 frames in a row below 0.02 m/s with positions within 5 mm.
3. `holding`: publishes the median measurement of those frames on `/pick_zone/box` if the whole box is inside the zone. `continue` runs on; that box is not stopped again.
4. `fault` (belt commanded off, stays until disabled): an unrecognised object comes into the zone ([below](#stopping-for-unrecognised-objects-v5c-step-3)), box passed the stop position, lost for 2 s, not still within 5 s, stopped outside the zone, no tracking messages for 2 s while running or stopping, belt reported running after a stop, conveyor command failed, or camera time going backwards.

`/pick_zone/box` is the last held measurement. **It stays latched after `continue` or disable: use it only while the state is `holding`.** The vacuum planner uses it (`pick_from_vision`).

## Stopping for unrecognised objects (V5c step 3)
While `running`, the stopper also looks at `unrecognised`. When the middle of such an object (the middle of its visible bounds) is between **x -0.20** (`unknown_x`) and the end of the zone (0.25) in **3 camera frames in a row** (`unknown_frames`), it stops the belt and goes to `fault: unrecognised object in the pick zone (...)`. Remove the object, then `set_enabled false`. While a box is `stopping` or `holding` this check is off (the picking program handles neighbours); it works again after `continue`.

**Why the line is not at the middle of the zone:** almost under the camera, **one object can be reported as separate things**. The camera loses a thin strip around the higher box, so the points fall apart. In the first Gazebo tests, with the line at x 0: a small box stacked on a large one was held as a "box" 0.15 x 0.15 x 0.395 m (`unknown` size); of a small box touching a large one, only the large box was held, as a normal `large`; one turned stack made the stopper lose a "box" while stopping. Positions measured with still boxes: stacked: separate "box" with the large box at x -0.06 to -0.03; turned stack: at 0.00; touching: separate boxes at -0.12 and from -0.06 on. **This behaviour of the detector is not changed.** The earlier line only avoids it for boxes that arrive on the belt. A stack or touching boxes **put down under the camera** can still be reported as a box.

| Test (**TESTED**, 2026-11-27) | Result |
|---|---|
| `test_zone_stopper`, made-up data (new: 3 frames in a row, before the line and past the zone, disable, neighbour while stopping or holding) | 33 of 33 stopper tests passed |
| Gazebo, `test_pick_zone_sim`: stacked, touching, turned stack on the moving belt, 2 runs each; a good box ahead is held first, then the belt stops for the object after `continue` | three completed runs with the final code (2026-11-27 and 2026-11-30): in each, the belt stopped in all 6 single-object cases and in the queue case; object middles at x -0.146 to -0.126 |

After this change these also passed: all 7 `rb3_vision` test files, 4 planning test files, the software stop (7 tests), 10 of 10 camera picks, and a fresh build from empty folders. In that software stop run the arm took 205 ms to stand still while carrying (120 ms in the earlier runs).

**Not stopped:** an object whose middle is already past x 0.25 when first seen; anything listed only as `cut_off`, including an object too long to be seen whole; anything the camera does not report at all (see Limits); a neighbour reported as a separate box just ahead of a held box can ride off after `continue`, because it is then past the stop position. Only three kinds of object were tried. A small unrecognised object closely behind a good box may stop the belt before that box is held. **Not a safety function.**

## Limits
- **Near the belt ends the camera sees tall boxes only partly** (a 0.25 m tall box is completely visible up to |x| = 0.653). Since V5a-2 such objects are not listed as boxes any more; their visible bounds are published as `cut_off` (see below). Before that, a large box there was reported up to 140 mm too short, or once not at all.
- **Three lists, but still not everything:** every group of at least 30 points is a box, `cut_off` or `unrecognised`. Smaller groups, things higher than 0.40 m or lower than 0.04 m, anything lower than 0.075 m within 12 mm of the side limits, and **whatever is hidden from the camera** are in none. **An empty result does not prove that the belt is empty.**
- A real depth camera often has no depth along an image edge. The image-border test needs depth values there: **check this before using a real camera.**
- An ID only follows a box while it is visible. After more than 1 s out of sight (or a simulation restart) it gets a new ID; nodes restarting also restart the numbering. Boxes of the same size cannot be recognised again.
- Two similar boxes closer than the matching distance, boxes moved by hand or by the arm, and speeds above the belt's 0.15 m/s are not tested.
- A box needs a flat top and some distance to its neighbours to be measured (3 cm tested on generated images; in one Gazebo test setup, 0.9 cm to a box turned 45 deg gave `unrecognised`, likely the two joined). Touching or stacked boxes may be `unrecognised`, or measured with an unknown size.
- **A tall box hides part of what is behind it** (seen from the camera). A lower box there is measured too small or not at all, with no sign in the messages. In Gazebo about 4 cm of a small box beside a large one was missing. The planner blocks or refuses for this ([vacuum_mtc.md](vacuum_mtc.md)); other users of these topics must handle it themselves.
- Boxes cut off by the ends of the searched area are skipped, including any within 1 cm of an end. Measurement noise makes a box close to that limit appear in some frames and not others (seen in Gazebo at 4 mm inside it: 8 of 20 frames). V3 tracking must allow for this.
- A square box has the same shape every 90 deg; a rectangular one every 180 deg.
- The robot arm over the belt has not been tested: it can hide boxes or be mistaken for one.
- The pick zone (x -0.25 to 0.25) is a starting value; arm reach for every box pose in it is not checked.
- Gazebo's camera noise is simple. Accuracy on a real camera needs calibration and its own tests.

## Unrecognised objects (V5b)
`unrecognised` lists groups that are seen completely but are not one flat-topped box: too few points, an uneven or badly filled top, or **many points outside the measured top face** (more than 30 and 0.5 % of the group, farther than 15 mm). The last check matters: a small box stacked on a large one was reported before as one narrow, tall box, and the large one disappeared.

The stopper also has a pick lock (`/pick_zone/set_pick_active`, std_srvs/SetBool, used by `pick_from_vision`): while `holding`, `true` makes `continue` fail until `false` or until the stopper is disabled.

All of `rb3_vision` (7 tests) passed with these changes (Gazebo, 2026-11-27); not tested with a real camera.

## Cut-off objects and guide rails (V5a-2)
`/vision/tracked_boxes` has a second list, `cut_off` (`rb3_vision_msgs/BeltRegion`, called `CutOffRegion` before V5b: x/y bounds and top of the **visible** points). A group is cut off when a point is within 3 pixels of the image border (exact test, all points), or when it reaches the end of the searched area (|x| > 0.69; the outermost 0.5 % of points on each side are not counted, because single depth outliers reached 16 mm past a box). It may reach farther out than reported; towards the middle it ends at the bounds. The other box topics only list complete boxes.

The guide rail tops are 0.04 m above the belt, the same as `min_height`. Depth noise put rail points into the area (Gazebo: up to 6 mm inside, 66 mm high). As cut-off objects, or joined to a nearby box, they caused false blocks and made a box disappear. So points lower than `belt.rail_height` (0.075 m) within `belt.rail_band` (0.012 m) of the side limits are ignored. The made-up test images had no rails before; they do now.

## Results (V4)
All **TESTED** in simulation only.

| Check | Result |
|---|---|
| `test_zone_stopper` (made-up data: three sizes, queue, every fault, yaw wrap, yaml matches the detector zone) | 17 of 17 pass |
| `test_pick_zone_sim`: 10 stops in a row, three sizes, turned boxes, y 0.64 to 0.76; 3 runs of the test (30 stops) | every box completely inside, least margin 40 mm; centre at most 13 mm from the target |
| published measurement against Gazebo truth (same 30 stops) | position at most 1.7 mm, size 1.2 mm, yaw 0.3 deg (limits 10 mm, 20 mm, 5 deg); box moved at most 0.5 mm in the next 1 s |
| two boxes in a row with `continue` (3 runs) | both held, in order, different IDs |
| simulation paused while the belt runs (3 runs) | fault "no camera tracking", belt commanded off, stays off until disabled |
| full `rb3_vision` suite with the V4 changes (7 tests, includes one more 10-stop run) | 7 of 7 pass; in that run least margin 41 mm, position 1.5 mm, size 1.2 mm, yaw 0.3 deg |
| manual run in the Gazebo window, default box layout (2026-11-27) | stop, continue, stop, disable without a fault; medium then small held at x +0.010 and -0.007 |
| arm reach, plan only (fake hardware, `rb3_1200e`, `vacuum_mtc` `pick_place` to the bin, suction off): 39 places = each size at both zone limits and the centre, y 0.64 / 0.70 / 0.76, plus 45 and 90 deg at both limits, y 0.70 | 39 of 39 planned on the first try, 10 solutions each |

The reach check places one box alone on the belt (others moved away) at given positions. It does not show that a pick executes, and does not cover `rb3_1200e_u`, other angles, neighbouring boxes or measured poses from the camera. The check script is not part of the repository.

The pause test shows the command to the conveyor node; a paused belt cannot be seen to stop. The other faults are tested only with made-up data. The first Gazebo run found that the stopper node crashed when logging a fault (rclpy refuses two severities from one line); fixed.

**Not tested:** other belt speeds, touching boxes, the arm over the belt, stopper process dying, real camera or conveyor.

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
