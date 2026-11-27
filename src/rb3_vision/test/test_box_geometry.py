"""box_geometry against ray-cast depth images with exactly known boxes (same camera model, pose and depth noise as the
warehouse world's camera). No ROS, no Gazebo."""
import math

import numpy as np
import pytest
from rb3_vision.box_geometry import BeltArea, DetectorSettings, classify, depth_to_points, find_boxes, analyse_belt, in_zone

W, H = 848, 480
FX = FY = W / 2 / math.tan(1.2043 / 2)
CX, CY = W / 2, H / 2
AREA = BeltArea()
CLASSES = {'small': (0.15, 0.15, 0.15), 'medium': (0.25, 0.20, 0.20), 'large': (0.35, 0.25, 0.25)}


def camera_transform():
    """link0 <- optical frame: camera 1.2 m above the belt centre, looking straight down, image right = +x."""
    m = np.eye(4)
    m[:3, :3] = np.column_stack(([1, 0, 0], [0, -1, 0], [0, 0, -1]))
    m[:3, 3] = [0.0, 0.70, 1.75]
    return m


def render(boxes, noise=0.007, seed=0, extra=()):
    """boxes: (x, y, yaw, length, width, height) standing on the belt; extra: ((x, y, z), (sx, sy, sz)) axis boxes."""
    t = camera_transform()
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    rays = np.stack(((u - CX) / FX, (v - CY) / FY, np.ones_like(u, float)), axis=-1) @ t[:3, :3].T
    origin = t[:3, 3]
    depth = (AREA.belt_z - origin[2]) / rays[..., 2]  # the belt plane; ray parameter = depth along the optical axis
    solids = [((x, y, AREA.belt_z + h / 2), (l, w, h), yaw) for x, y, yaw, l, w, h in boxes]
    solids += [(c, s, 0.0) for c, s in extra]
    for centre, size, yaw in solids:
        c, s = math.cos(yaw), math.sin(yaw)
        rot = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        o = (origin - centre) @ rot
        d = rays @ rot
        d = np.where(np.abs(d) < 1e-12, 1e-12, d)
        a = (-np.array(size) / 2 - o) / d
        b = (np.array(size) / 2 - o) / d
        near, far = np.minimum(a, b).max(axis=-1), np.maximum(a, b).min(axis=-1)
        depth = np.where((near <= far) & (near > 0) & (near < depth), near, depth)
    return (depth + np.random.default_rng(seed).normal(0.0, noise, depth.shape)).astype(np.float32)


def detect(boxes, **kwargs):
    points, pixels = depth_to_points(render(boxes, **kwargs), FX, FY, CX, CY, camera_transform())
    return find_boxes(points, pixels, AREA)


def yaw_error(measured, true, square):
    period = 90.0 if square else 180.0
    return abs((math.degrees(measured - true) + period / 2) % period - period / 2)


def check(found, true):
    x, y, yaw, length, width, height = true
    assert abs(found.length - length) <= 0.02 and abs(found.width - width) <= 0.02, (found, true)
    assert abs(found.height - height) <= 0.02, (found, true)
    assert math.dist((found.x, found.y, found.z), (x, y, AREA.belt_z + height / 2)) <= 0.01, (found, true)
    assert yaw_error(found.yaw, yaw, length == width) <= 5.0, (found, true)


@pytest.mark.parametrize('name', list(CLASSES))
def test_each_class_over_many_positions_and_angles(name):
    length, width, height = CLASSES[name]
    rng = np.random.default_rng(7)
    worst = np.zeros(3)
    for i in range(40):
        true = (rng.uniform(-0.45, 0.45), rng.uniform(0.69, 0.71), rng.uniform(-math.pi / 2, math.pi / 2),
                length, width, height)
        if name != 'large':
            true = (true[0], rng.uniform(0.67, 0.73), *true[2:])
        found = detect([true], seed=i)
        assert len(found) == 1, (true, found)
        check(found[0], true)
        assert classify(found[0], CLASSES, 0.025) == name
        worst = np.maximum(worst, [max(abs(found[0].length - length), abs(found[0].width - width),
                                       abs(found[0].height - height)),
                                   math.dist((found[0].x, found[0].y, found[0].z),
                                             (true[0], true[1], AREA.belt_z + height / 2)),
                                   yaw_error(found[0].yaw, true[2], length == width)])
    print(f'{name}: worst size error {worst[0] * 1000:.1f} mm, position {worst[1] * 1000:.1f} mm, yaw {worst[2]:.1f} deg')


def test_several_boxes_with_a_3cm_gap_stay_separate():
    true = [(-0.40, 0.70, 0.0, 0.15, 0.15, 0.15), (-0.22, 0.70, 0.0, 0.15, 0.15, 0.15),
            (0.06, 0.70, 0.0, 0.35, 0.25, 0.25), (0.45, 0.70, 0.4, 0.25, 0.20, 0.20)]
    found = detect(true)
    assert len(found) == 4
    for f, t in zip(found, true):
        check(f, t)


def test_unmatched_size_is_unknown():
    found = detect([(0.0, 0.70, 0.3, 0.30, 0.12, 0.10)])
    assert len(found) == 1
    check(found[0], (0.0, 0.70, 0.3, 0.30, 0.12, 0.10))
    assert classify(found[0], CLASSES, 0.025) == 'unknown'


def test_empty_belt_and_guide_rails_give_nothing():
    rails = [((0.0, 0.70 + s * 0.24, AREA.belt_z + 0.02), (1.4, 0.02, 0.04)) for s in (-1, 1)]
    assert detect([], extra=rails) == []


def test_box_cut_off_at_the_end_of_the_area_is_skipped():
    assert detect([(0.68, 0.70, 0.0, 0.25, 0.20, 0.20)]) == []


def test_l_shaped_group_is_not_reported_as_one_box():
    boxes, cut, odd = detect_three([(0.0, 0.66, 0.0, 0.36, 0.10, 0.15), (-0.13, 0.80, 0.0, 0.10, 0.18, 0.15)])
    assert boxes == [] and cut == [] and len(odd) == 1 and covers(odd[0], -0.18, 0.18, 0.61, 0.89)


def test_pick_zone_needs_the_whole_box():
    inside, across = detect([(0.0, 0.70, 0.0, 0.15, 0.15, 0.15), (0.24, 0.70, 0.0, 0.15, 0.15, 0.15)])
    assert in_zone(inside, -0.25, 0.25) and not in_zone(across, -0.25, 0.25)


def detect_all(boxes, **kwargs):
    points, pixels = depth_to_points(render(boxes, **kwargs), FX, FY, CX, CY, camera_transform())
    return analyse_belt(points, pixels, AREA, image_size=(W, H))[:2]


def detect_three(boxes, **kwargs):
    points, pixels = depth_to_points(render(boxes, **kwargs), FX, FY, CX, CY, camera_transform())
    return analyse_belt(points, pixels, AREA, image_size=(W, H))


@pytest.mark.parametrize('side', [1, -1])
def test_objects_cut_off_by_the_image_or_area_are_never_boxes_and_never_vanish(side):
    """Large box moved outwards across the image border, several angles: complete and exact, or reported as cut off with
    bounds that reach as far towards the middle as the box really does."""
    seen_cut_off = seen_complete = 0
    for yaw_deg in (0.0, 30.0, 60.0, 90.0):
        yaw = math.radians(yaw_deg)
        half = 0.175 * abs(math.cos(yaw)) + 0.125 * abs(math.sin(yaw))
        for k, x in enumerate(np.arange(0.30, 0.801, 0.025)):
            true = (side * float(x), 0.70, yaw, 0.35, 0.25, 0.25)
            boxes, cut = detect_all([true], seed=k)
            assert len(boxes) + len(cut) == 1, (side, yaw_deg, x, boxes, cut)
            if boxes:
                check(boxes[0], true)
                assert x + half <= 0.66, 'a box reaching past the visible area was measured as complete'
                seen_complete += 1
            else:
                inner = cut[0].x_min if side > 0 else -cut[0].x_max
                assert inner <= float(x) - half + 0.01, (side, yaw_deg, x, cut)
                assert cut[0].z_max >= AREA.belt_z + 0.25 - 0.03
                seen_cut_off += 1
    assert seen_complete > 10 and seen_cut_off > 20


def test_a_cut_off_box_does_not_hide_a_complete_one():
    boxes, cut = detect_all([(0.0, 0.70, 0.0, 0.25, 0.20, 0.20), (0.62, 0.70, 0.0, 0.35, 0.25, 0.25)])
    assert len(boxes) == 1 and len(cut) == 1
    assert 0.42 <= cut[0].x_min <= 0.445          # covers the true edge; depth noise only makes it a little wider


def test_empty_belt_has_nothing_cut_off():
    assert detect_three([]) == ([], [], [])


@pytest.mark.parametrize('side', [1, -1])
def test_noise_does_not_make_a_fully_visible_box_near_the_end_cut_off(side):
    """A small box whose edge is 25 mm inside the searched area (15 mm inside the margin), many noise samples."""
    true = (side * 0.600, 0.70, 0.0, 0.15, 0.15, 0.15)
    for seed in range(20):
        boxes, cut = detect_all([true], seed=seed)
        assert len(boxes) == 1 and not cut, (seed, boxes, cut)
        check(boxes[0], true)


# the two guide rails of the warehouse conveyor: tops 4 cm above the belt (= min_height), inner faces at the search limits
RAILS = (((0.0, 0.46, AREA.belt_z + 0.02), (1.4, 0.02, 0.04)), ((0.0, 0.94, AREA.belt_z + 0.02), (1.4, 0.02, 0.04)))


def test_guide_rails_give_no_cut_off_objects():
    for seed in range(20):
        assert detect_three([], extra=RAILS, seed=seed) == ([], [], []), seed


@pytest.mark.parametrize('side', [1, -1])
def test_guide_rails_do_not_make_a_box_near_the_end_cut_off(side):
    true = (side * 0.600, 0.70, 0.0, 0.15, 0.15, 0.15)
    for seed in range(20):
        boxes, cut = detect_all([true], extra=RAILS, seed=seed)
        assert len(boxes) == 1 and not cut, (seed, boxes, cut)
        check(boxes[0], true)


def test_a_box_against_a_rail_keeps_its_width():
    true = (0.0, 0.47 + 0.125, 0.0, 0.35, 0.25, 0.25)
    boxes, cut = detect_all([true], extra=RAILS)
    assert len(boxes) == 1 and not cut
    check(boxes[0], true)
    assert abs(boxes[0].width - 0.25) <= 0.008, boxes[0]


@pytest.mark.parametrize('side', [1, -1])
def test_a_few_stray_points_past_the_area_end_do_not_cut_a_box_off(side):
    """Gazebo's depth noise throws single points up to 16 mm past an edge. The box's edge is 25 mm inside the area."""
    true = (side * 0.600, 0.70, 0.0, 0.15, 0.15, 0.15)
    points, pixels = depth_to_points(render([true]), FX, FY, CX, CY, camera_transform())
    first = np.nonzero((np.abs(points[:, 2] - (AREA.belt_z + 0.15)) < 0.03) & (side * points[:, 0] > 0.66)
                       & (np.abs(points[:, 1] - 0.70) < 0.02))[0][0]
    reach = np.arange(0.674, 0.6931, 0.002)          # a thin trail joined to the box, ending past the edge margin
    stray = np.repeat(points[first:first + 1], len(reach), axis=0)
    stray[:, 0] = side * reach
    both = (np.vstack((points, stray)), np.vstack((pixels, np.repeat(pixels[first:first + 1], len(reach), axis=0))))
    boxes, cut = analyse_belt(*both, AREA, image_size=(W, H))[:2]
    assert len(boxes) == 1 and not cut, (boxes, cut)
    check(boxes[0], true)
    # without the outlier removal (as before the fix) the same points do cut the box off
    boxes, cut = analyse_belt(*both, AREA, DetectorSettings(trim_percent=0.0), image_size=(W, H))[:2]
    assert not boxes and len(cut) == 1


LARGE_BOX = (0.0, 0.70, 0.0, 0.35, 0.25, 0.25)


def covers(region, x0, x1, y0, y1, slack=0.012):
    return (region.x_min <= x0 + slack and region.x_max >= x1 - slack
            and region.y_min <= y0 + slack and region.y_max >= y1 - slack)


def test_a_small_box_stacked_on_a_large_one_leaves_nothing_out():
    for seed in range(5):
        boxes, cut, odd = detect_three([LARGE_BOX], extra=RAILS + (((0.05, 0.70, 0.875), (0.15, 0.15, 0.15)),), seed=seed)
        assert boxes == [] and cut == [] and len(odd) == 1, (boxes, odd)
        assert covers(odd[0], -0.175, 0.175, 0.575, 0.825) and odd[0].z_max >= 0.95 - 0.01


@pytest.mark.parametrize('dy', [0.0, 0.05, -0.05])
@pytest.mark.parametrize('side', [1, -1])
def test_a_low_box_touching_a_tall_one_leaves_nothing_out(side, dy):
    small = (side * 0.250, 0.70 + dy, 0.0, 0.15, 0.15, 0.15)       # touching: 0.175 + 0.075
    for seed in range(5):
        boxes, cut, odd = detect_three([LARGE_BOX, small], extra=RAILS, seed=seed)
        found = [(b.x - b.length / 2, b.x + b.length / 2) for b in boxes]
        if odd:
            assert boxes == [] and covers(odd[0], *sorted((-side * 0.175, side * 0.325)), 0.575, 0.825), (boxes, odd)
        else:   # only acceptable if both were measured separately and correctly
            assert len(boxes) == 2, (found, odd)
            for b, true in zip(boxes, sorted([LARGE_BOX, small])):
                check(b, true)


def test_two_equal_boxes_side_by_side_are_covered_by_what_is_reported():
    boxes, cut, odd = detect_three([(0.0, 0.70, 0.0, 0.15, 0.15, 0.15), (0.151, 0.70, 0.0, 0.15, 0.15, 0.15)],
                                   extra=RAILS)
    assert len(boxes) + len(odd) == 1 and not cut
    if boxes:                       # one flat 30 x 15 cm top: it covers both and has no known class
        assert boxes[0].length == pytest.approx(0.301, abs=0.02)
        assert classify(boxes[0], CLASSES, 0.025) == 'unknown'


@pytest.mark.parametrize('name', list(CLASSES))
def test_single_boxes_are_never_unrecognised(name):
    length, width, height = CLASSES[name]
    rng = np.random.default_rng(7)
    for seed in range(25):
        true = (float(rng.uniform(-0.42, 0.42)), float(rng.uniform(0.66, 0.74)), float(rng.uniform(-1.5, 1.5)),
                length, width, height)
        boxes, cut, odd = detect_three([true], extra=RAILS, seed=seed)
        assert len(boxes) == 1 and not cut and not odd, (true, boxes, cut, odd)
