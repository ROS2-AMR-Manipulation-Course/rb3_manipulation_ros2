"""box_tracker on made-up measurements with known motion. No ROS, no Gazebo."""
from types import SimpleNamespace

import numpy as np
import pytest
from rb3_vision.box_tracker import Tracker

RATE = 0.14                      # s between frames (about the detector's rate in Gazebo)
SMALL, LARGE = (0.15, 0.15, 0.15), (0.35, 0.25, 0.25)


def box(x, size=SMALL, y=0.70, noise=0.0, rng=None):
    n = rng.normal(0.0, noise, 3) if noise else np.zeros(3)
    return SimpleNamespace(x=x + n[0], y=y + n[1], z=0.625 + n[2], length=size[0], width=size[1], height=size[2])


def test_moving_boxes_keep_ids_and_speed_is_accurate_with_noise():
    for seed in range(20):
        tracker, rng, ids = Tracker(), np.random.default_rng(seed), None
        for k in range(30):
            t = k * RATE
            boxes = [box(x0 + 0.15 * t, size, noise=0.003, rng=rng)
                     for x0, size in ((-0.60, SMALL), (-0.42, SMALL), (-0.10, LARGE))]
            tracks = tracker.update(t, boxes)
            now = [tr.id for tr in tracks]
            ids = ids or now
            assert now == ids
            if t > 0.9:
                for tr in tracks:
                    assert tr.velocity_valid
                    assert abs(tr.velocity[0] - 0.15) <= 0.02 and abs(tr.velocity[1]) <= 0.02


def test_velocity_is_not_valid_at_once():
    tracker = Tracker()
    valid_at = None
    for k in range(10):
        (track,) = tracker.update(k * RATE, [box(0.15 * k * RATE)])
        assert type(track.velocity_valid) is bool      # goes into a ROS bool field
        if track.velocity_valid and valid_at is None:
            valid_at = k * RATE
    assert 0.5 <= valid_at <= 0.7


def test_belt_stops_and_starts_within_the_settling_time():
    def true_x(t):      # runs, stops at 2 s, restarts at 5 s
        return 0.15 * min(t, 2.0) + 0.15 * max(t - 5.0, 0.0)

    tracker, ids = Tracker(), set()
    for k in range(55):
        t = k * RATE
        (track,) = tracker.update(t, [box(true_x(t))])
        ids.add(track.id)
        if 3.1 < t < 5.0:
            assert abs(track.velocity[0]) <= 0.02, t
        if t > 6.1:
            assert abs(track.velocity[0] - 0.15) <= 0.02, t
    assert len(ids) == 1


def test_short_dropout_keeps_the_id_moving_and_at_a_stop():
    for stops in (False, True):
        tracker, ids = Tracker(), set()
        for k in range(30):
            t = k * RATE
            x = 0.15 * (min(t, 1.5) if stops else t)
            seen = not (1.5 < t < 2.2)
            ids.update(tr.id for tr in tracker.update(t, [box(x)] if seen else []))
        assert len(ids) == 1, stops


def test_long_loss_gives_a_new_id_that_is_never_reused():
    tracker = Tracker()
    first = tracker.update(0.0, [box(0.0)])[0].id
    tracker.update(0.5, [])
    tracker.update(1.2, [])
    again = tracker.update(1.3, [box(0.0)])[0].id
    assert again != first and again > first


def test_a_box_of_another_size_at_the_same_place_is_a_new_box():
    tracker = Tracker()
    a = tracker.update(0.0, [box(0.0, SMALL)])[0].id
    assert tracker.update(0.1, [box(0.0, LARGE)])[0].id != a


def test_order_of_detections_does_not_matter():
    tracker = Tracker()
    a, b = (tr.id for tr in tracker.update(0.0, [box(-0.2), box(0.0)]))
    assert [tr.id for tr in tracker.update(0.1, [box(0.015), box(-0.185)])] == [b, a]


def test_time_going_backwards_starts_again_and_equal_stamps_are_an_error():
    tracker = Tracker()
    first = tracker.update(10.0, [box(0.0)])[0].id
    with pytest.raises(ValueError):
        tracker.update(10.0, [box(0.0)])
    assert tracker.update(1.0, [box(0.0)])[0].id != first
