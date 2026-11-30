"""zone_stopper on made-up frames, including every fault. No ROS, no Gazebo."""
import math
import os
from types import SimpleNamespace

import pytest
import yaml
from rb3_vision.zone_stopper import StopperSettings, ZoneStopper, half_extent_x, measure

DT = 0.14


def box(track_id=1, x=0.0, vx=0.0, size=(0.15, 0.15, 0.15), yaw=0.0, valid=True):
    return SimpleNamespace(track_id=track_id, x=x, y=0.70, z=0.625, length=size[0], width=size[1], height=size[2],
                           yaw=yaw, vx=vx, vy=0.0, velocity_valid=valid)


class Belt:
    """A little simulation: boxes move while the belt is on; it reacts to a command `lag` s later."""

    def __init__(self, positions, lag=0.12, size=(0.15, 0.15, 0.15), settings=StopperSettings()):
        self.positions, self.lag, self.size = dict(positions), lag, size
        self.stopper = ZoneStopper(settings)
        self.t, self.commands, self.on, self.held, self.log = 0.0, [], False, [], []
        self.apply(self.stopper.enable(0.0))

    def apply(self, actions):
        for kind, value in actions:
            self.log.append((self.t, kind, value))
            if kind == 'belt':
                self.commands.append((self.t + self.lag, value))
            else:
                self.held.append(value)

    def run(self, seconds):
        for _ in range(int(round(seconds / DT))):
            speed = 0.15 if self.on else 0.0
            for step in range(14):
                t = self.t + step * 0.01
                for due, value in list(self.commands):
                    if due <= t:
                        self.on = value
                        self.commands.remove((due, value))
                if self.on:
                    self.positions = {k: x + 0.0015 for k, x in self.positions.items()}
            self.t += DT
            boxes = [box(k, x, speed, self.size) for k, x in self.positions.items()]
            self.apply(self.stopper.frame(self.t, boxes, self.t))


@pytest.mark.parametrize('size', [(0.15, 0.15, 0.15), (0.25, 0.20, 0.20), (0.35, 0.25, 0.25)])
def test_stops_with_the_whole_box_in_the_zone(size):
    for k in range(25):
        belt = Belt({1: -0.50 + 0.003 * k}, size=size)
        belt.run(8.0)
        assert belt.stopper.state == 'holding', belt.stopper.reason
        assert abs(belt.held[0].x) <= 0.04 and len(belt.held) == 1
        assert not belt.on


def test_two_boxes_are_stopped_one_after_the_other():
    belt = Belt({1: -0.22, 2: -0.52})
    belt.run(6.0)
    assert belt.stopper.state == 'holding' and belt.held[-1].track_id == 1
    belt.apply(belt.stopper.resume(belt.t))
    belt.run(6.0)
    assert belt.stopper.state == 'holding' and [h.track_id for h in belt.held] == [1, 2]


def test_enable_with_a_box_at_the_target_stops_it_and_one_already_past_is_ignored():
    belt = Belt({1: 0.02})
    belt.run(4.0)
    assert belt.stopper.state == 'holding'
    belt = Belt({1: 0.30})
    belt.run(2.0)
    assert belt.stopper.state == 'running' and not belt.held


def stopping(settings=StopperSettings()):
    s = ZoneStopper(settings)
    s.enable(0.0)
    assert s.frame(0.1, [box(x=-0.2, vx=0.15)], 0.1) == []
    assert s.frame(0.2, [box(x=0.0, vx=0.15)], 0.2) == [('belt', False)]
    return s


def feed(s, until, make, start=0.3):
    t = start
    while t <= until and s.state == 'stopping':
        s.frame(t, make(t), t)
        t += DT
    return s


def test_a_single_slow_reading_is_not_enough_and_the_early_lag_does_not_count():
    s = stopping()
    assert s.frame(0.3, [box(vx=0.0)], 0.3) == [] and s.state == 'stopping'   # inside settle_wait
    feed(s, 4.0, lambda t: [box(vx=0.0 if int(t / DT) % 3 else 0.1)], start=1.3)
    assert s.state == 'stopping'                                              # never 5 still frames in a row
    feed(s, 5.1, lambda t: [box(vx=0.0)], start=4.1)
    assert s.state == 'holding'


@pytest.mark.parametrize('make, reason', [
    (lambda t: [box(vx=0.15)], 'did not come to rest'),
    (lambda t: [], 'lost box'),
    (lambda t: [box(x=0.2)], 'outside the pick zone'),
    (lambda t: [box(valid=False)], 'did not come to rest'),
])
def test_faults_while_stopping(make, reason):
    s = feed(stopping(), 9.0, make)
    assert s.state == 'fault' and reason in s.reason


def test_positions_that_still_creep_do_not_count_as_still():
    s = feed(stopping(), 9.0, lambda t: [box(x=-0.05 + 0.019 * t, vx=0.019)])
    assert s.state == 'fault' and 'did not come to rest' in s.reason


def test_watchdog_stops_the_belt_without_frames_but_not_while_holding_or_idle():
    s = ZoneStopper()
    assert s.tick(100.0) == []
    s.enable(0.0)
    assert s.tick(1.9) == [] and s.tick(2.1) == [('belt', False)]
    assert s.state == 'fault' and 'no camera tracking' in s.reason
    s = feed(stopping(), 3.0, lambda t: [box()])
    assert s.state == 'holding' and s.tick(100.0) == []


def test_box_passing_the_target_between_frames_is_a_fault():
    s = ZoneStopper()
    s.enable(0.0)
    s.frame(0.1, [box(x=-0.2, vx=0.15)], 0.1)
    assert s.frame(2.0, [box(x=0.09, vx=0.15)], 0.5) == [('belt', False)]
    assert 'passed the stop position' in s.reason


def test_belt_running_when_it_should_not_and_failed_commands():
    s = feed(stopping(), 3.0, lambda t: [box()])
    assert s.belt_report(True, 0.3) == []                       # within the grace time of the stop command
    assert s.belt_report(True, 5.0) == [('belt', False)] and s.state == 'fault'
    assert s.belt_report(True, 6.5) == [('belt', False)]        # stop is sent again while it keeps running
    assert s.resume(7.0) == [] and s.enable(7.0) == []          # a fault is only left through disable
    assert s.disable() == [('belt', False)] and s.state == 'idle'
    assert s.belt_report(True, 9.0) == []                       # idle: manual belt use is allowed
    s.enable(10.0)
    assert s.belt_failed('timeout', 10.1) == [('belt', False)] and s.state == 'fault'


def test_time_going_backwards_is_a_fault():
    s = ZoneStopper()
    s.enable(0.0)
    s.frame(5.0, [], 0.1)
    assert s.frame(1.0, [], 0.2) == [('belt', False)] and 'backwards' in s.reason


def test_measurement_averages_yaw_across_the_wrap():
    near_90 = [box(size=(0.35, 0.25, 0.25), yaw=math.radians(a)) for a in (89.0, -89.0, 90.0)]
    assert abs(abs(math.degrees(measure(1, near_90).yaw)) - 90.0) < 1.0
    square = [box(yaw=math.radians(a)) for a in (44.0, -44.0, 45.0)]
    assert abs(abs(math.degrees(measure(1, square).yaw)) - 45.0) < 1.5
    assert half_extent_x(box(size=(0.35, 0.25, 0.25), yaw=math.pi / 2)) == pytest.approx(0.125)


def test_yaml_zone_matches_the_detector_and_lists_every_setting():
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'box_detector.yaml')
    with open(path) as f:
        config = yaml.safe_load(f)
    zone = config['box_detector']['ros__parameters']['pick_zone']
    stopper = config['pick_zone_stopper']['ros__parameters']
    assert (stopper['zone_x_min'], stopper['zone_x_max']) == (zone['x_min'], zone['x_max'])
    assert set(stopper) == set(StopperSettings.__dataclass_fields__)


def test_pick_lock_blocks_continue_until_released_or_disabled():
    s = ZoneStopper()
    assert s.set_pick(True)[0] is False and s.set_pick(False)[0] is False     # nothing held
    s = feed(stopping(), 3.0, lambda t: [box()])
    assert s.state == 'holding'
    assert s.set_pick(False)[0] is False                                     # nothing to finish
    assert s.set_pick(True)[0] is True and s.set_pick(True)[0] is False       # one pick at a time
    assert s.resume(4.0) == [] and s.state == 'holding'
    assert s.set_pick(False)[0] is True
    assert s.resume(4.1) == [('belt', True)]
    s = feed(stopping(), 3.0, lambda t: [box()])
    s.set_pick(True)
    assert s.disable() == [('belt', False)] and s.pick_active is False        # a failed pick is cleared this way


def test_belt_started_by_hand_during_a_pick_is_a_fault():
    s = feed(stopping(), 3.0, lambda t: [box()])
    s.set_pick(True)
    assert s.belt_report(True, 10.0) == [('belt', False)] and s.state == 'fault'
    assert s.set_pick(False)[0] is False and s.resume(11.0) == []


def test_software_stop_faults_every_active_state_and_only_disable_leaves_it():
    assert ZoneStopper().software_stop('stopped', 0.0) == []                 # idle: nothing to stop
    running = ZoneStopper()
    running.enable(0.0)
    holding = feed(stopping(), 3.0, lambda t: [box()])
    holding.set_pick(True)
    for s in (running, stopping(), holding):
        assert s.software_stop('stopped', 5.0) == [('belt', False)] and s.state == 'fault'
        assert 'software stop' in s.reason
        assert s.resume(6.0) == [] and s.enable(6.0) == [] and s.state == 'fault'
        reason = s.reason
        assert s.software_stop('again', 7.0) == [('belt', False)] and s.reason == reason
        assert s.disable() == [('belt', False)] and s.state == 'idle'


def region(centre, length=0.35):
    return SimpleNamespace(x_min=centre - length / 2, x_max=centre + length / 2, y_min=0.58, y_max=0.82)


def unknown_frames(stopper, centres, start=1.0):
    """One frame per entry (None: nothing unrecognised in it). Returns all actions."""
    actions = []
    for k, centre in enumerate(centres):
        t = start + DT * k
        actions += stopper.frame(t, [], t, [] if centre is None else [region(centre)])
    return actions


def running_stopper():
    s = ZoneStopper()
    s.enable(0.9)
    return s


def test_unrecognised_object_in_the_zone_stops_after_three_frames():
    s = running_stopper()
    assert unknown_frames(s, [0.01, 0.03]) == [] and s.state == 'running'
    assert unknown_frames(s, [0.05], 1.0 + 2 * DT) == [('belt', False)]
    assert s.state == 'fault' and 'unrecognised object' in s.reason and 'x -0.12 to 0.22' in s.reason
    assert s.resume(2.0) == [] and s.enable(2.0) == [] and s.state == 'fault'
    assert s.disable() == [('belt', False)] and s.state == 'idle'


def test_frames_must_be_in_a_row():
    s = running_stopper()
    assert unknown_frames(s, [0.01, 0.03, None, 0.07, 0.09, None, 0.13, 0.15]) == [] and s.state == 'running'


@pytest.mark.parametrize('centre', [-0.60, -0.30, -0.21, 0.26, 0.45])
def test_unrecognised_object_before_the_line_or_past_the_zone_does_not_stop(centre):
    s = running_stopper()
    assert unknown_frames(s, [centre] * 20) == [] and s.state == 'running'


def test_an_object_is_still_seen_after_disable_and_the_count_starts_again():
    s = running_stopper()
    unknown_frames(s, [0.01, 0.03])
    s.disable()
    s.enable(2.0)
    assert unknown_frames(s, [0.05, 0.07], 2.1) == [] and s.state == 'running'


def test_while_a_box_is_stopping_or_held_a_neighbour_does_not_fault_but_it_does_after_continue():
    s = stopping()
    assert unknown_frames(s, [0.10] * 5, 0.3) == [] and s.state == 'stopping'
    s = feed(stopping(), 3.0, lambda t: [box()])
    assert s.state == 'holding'
    assert unknown_frames(s, [0.10] * 5, 20.0) == [] and s.state == 'holding'
    s.resume(30.0)
    assert unknown_frames(s, [0.10] * 3, 30.1) == [('belt', False)] and s.state == 'fault'


@pytest.mark.parametrize('centre', [-0.20, -0.12, -0.01, 0.25])
def test_the_line_for_unrecognised_objects_lies_before_the_stop_position(centre):
    s = running_stopper()
    assert unknown_frames(s, [centre] * 3) == [('belt', False)]
