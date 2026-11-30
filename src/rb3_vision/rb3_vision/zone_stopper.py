"""Decides when to stop the conveyor so a tracked box ends up in the pick zone, waits for it to be still and measures it.
Plain Python (no ROS). NOT a safety function.

While holding, a pick can lock the belt (set_pick): continue is then refused until the pick releases the lock; only
disable removes the lock of a pick that never does (it failed: check the cell first).

states   idle      does nothing (the belt may be used by hand)
         running   belt commanded on, waiting for a box to reach the stop position
         stopping  belt commanded off, waiting for the box to be still
         holding   the box is measured and lies completely in the zone; waits for resume()
         fault     belt commanded off; only disable() leaves this state
Unrecognised objects (not measured as one box): while running, the belt is stopped with a fault when the middle of one
lies between `unknown_x` and the end of the zone in `unknown_frames` frames in a row. `unknown_x` lies before the
middle of the zone on purpose: almost under the camera, stacked or touching boxes were reported as separate boxes.
Every method returns a list of actions: ('belt', True/False) and ('held', Measurement).
Frame times are camera time stamps; `now` is a real (monotonic) clock used only for the two watchdog checks.
"""
import math
from dataclasses import dataclass
from statistics import median


@dataclass
class StopperSettings:
    zone_x_min: float = -0.25
    zone_x_max: float = 0.25
    target_x: float = 0.0          # where the box centre should come to rest
    lead_time: float = 0.15        # s from a camera image to the belt standing still
    max_past_target: float = 0.05  # a box farther past the target is no longer stopped
    unknown_x: float = -0.20       # an unrecognised object is stopped once its middle has come this far
    unknown_frames: int = 3        # ... in this many frames in a row
    settle_wait: float = 1.0       # s after the stop command before measurements count (the speed estimate lags)
    still_speed: float = 0.02      # m/s
    still_frames: int = 5          # consecutive still frames needed
    still_spread: float = 0.005    # m; the positions of those frames lie this close together
    settle_timeout: float = 5.0    # s
    lost_timeout: float = 2.0      # s without seeing the box being stopped
    watchdog: float = 2.0          # real s without any frame while running or stopping
    belt_grace: float = 1.0        # real s after a stop command before a "belt running" report is a fault


@dataclass
class Measurement:
    track_id: int
    x: float
    y: float
    z: float
    length: float
    width: float
    height: float
    yaw: float


def half_extent_x(box):
    return abs(box.length / 2 * math.cos(box.yaw)) + abs(box.width / 2 * math.sin(box.yaw))


def measure(track_id, samples):
    """Median position and size; yaw averaged on the circle (a near-square repeats every 90 deg, others every 180)."""
    mid = {k: median(getattr(s, k) for s in samples) for k in ('x', 'y', 'z', 'length', 'width', 'height')}
    turns = 4 if mid['length'] - mid['width'] < 0.02 else 2
    yaw = math.atan2(sum(math.sin(turns * s.yaw) for s in samples),
                     sum(math.cos(turns * s.yaw) for s in samples)) / turns
    return Measurement(track_id=track_id, yaw=yaw, **mid)


class ZoneStopper:
    """Boxes need: track_id, x, y, z, length, width, height, yaw, vx, vy, velocity_valid.
    Unrecognised objects need: x_min, x_max, y_min, y_max."""

    def __init__(self, settings=StopperSettings()):
        self.settings = settings
        self.state, self.reason = 'idle', ''
        self._clear()

    def _clear(self):
        self.pick_active = False
        self.served, self.approaching = set(), set()
        self.target, self.samples = None, []
        self.unknown_count = 0
        self.stamp = self.stop_stamp = self.seen_stamp = None
        self.last_frame = self.stop_time = None

    def _to(self, state, reason=''):
        self.state, self.reason = state, reason

    def _fault(self, reason, now):
        self._to('fault', reason)
        self.stop_time = now
        return [('belt', False)]

    # ---- commands
    def enable(self, now):
        if self.state != 'idle':
            return []
        self._clear()
        self.last_frame = now
        self._to('running')
        return [('belt', True)]

    def disable(self):
        self.pick_active = False
        self._to('idle')
        return [('belt', False)]

    def set_pick(self, active):
        """Locks (True) or releases (False) the held belt for one pick. Returns (success, message)."""
        if active:
            if self.state != 'holding':
                return False, f'no held box (state {self.state})'
            if self.pick_active:
                return False, 'a pick is already in progress'
        else:
            if self.state != 'holding' or not self.pick_active:
                return False, f'no pick to finish (state {self.state})'
        self.pick_active = active
        return True, 'belt locked for the pick' if active else 'pick finished, belt unlocked'

    def resume(self, now):
        """Continue after a held box (it is not stopped again). Refused while a pick is in progress."""
        if self.state != 'holding' or self.pick_active:
            return []
        self.served.add(self.target)
        self.target, self.samples, self.last_frame = None, [], now
        self.unknown_count = 0
        self._to('running')
        return [('belt', True)]

    # ---- inputs
    def belt_failed(self, reason, now):
        if self.state in ('idle', 'fault'):
            return []
        return self._fault(f'belt command failed: {reason}', now)

    def belt_report(self, running, now):
        if not running or self.state == 'idle' or self.state == 'running':
            return []
        if now - self.stop_time <= self.settings.belt_grace:
            return []
        if self.state == 'fault':
            self.stop_time = now
            return [('belt', False)]
        return self._fault('the belt is running although it was stopped', now)

    def software_stop(self, reason, now):
        """The cell's software stop (cell_stop): fault in every active state; the first fault reason is kept."""
        if self.state == 'idle':
            return []
        if self.state == 'fault':
            return [('belt', False)]
        return self._fault(f'software stop: {reason}', now)

    def tick(self, now):
        if self.state in ('running', 'stopping') and now - self.last_frame > self.settings.watchdog:
            return self._fault(f'no camera tracking for {self.settings.watchdog} s', now)
        return []

    def frame(self, stamp, boxes, now, unrecognised=()):
        previous, self.stamp = self.stamp, stamp
        self.last_frame = now
        if self.state in ('idle', 'fault'):
            return []
        if previous is not None and stamp < previous:
            return self._fault('camera time went backwards (simulation restarted?)', now)
        if self.state == 'running':
            return self._unknown(unrecognised, now) or self._running(stamp, boxes, now)
        if self.state == 'stopping':
            return self._stopping(stamp, boxes, now)
        return []

    def _unknown(self, regions, now):
        """Do not let something that cannot be measured ride on and fall off the end. One already past the zone when it
        is first seen is not stopped (like a box that is past the stop position)."""
        s = self.settings
        there = [r for r in regions if s.unknown_x <= (r.x_min + r.x_max) / 2 <= s.zone_x_max]
        self.unknown_count = self.unknown_count + 1 if there else 0
        if self.unknown_count < s.unknown_frames:
            return []
        r = there[0]
        return self._fault(f'unrecognised object in the pick zone (x {r.x_min:.2f} to {r.x_max:.2f}, '
                           f'y {r.y_min:.2f} to {r.y_max:.2f}): remove it, then disable', now)

    def _running(self, stamp, boxes, now):
        s = self.settings
        limit = s.target_x + s.max_past_target
        candidates = []
        for box in boxes:
            if box.track_id in self.served:
                continue
            if box.x > limit:
                if box.track_id in self.approaching:
                    return self._fault(f'box {box.track_id} passed the stop position', now)
                continue  # was already past it when first seen
            self.approaching.add(box.track_id)
            if box.x + half_extent_x(box) <= s.zone_x_max:
                candidates.append(box)
        if not candidates:
            return []
        box = max(candidates, key=lambda b: b.x)
        speed = max(box.vx, 0.0) if box.velocity_valid else 0.0
        if box.x + speed * s.lead_time < s.target_x:
            return []
        self.target, self.samples = box.track_id, []
        self.stop_stamp = self.seen_stamp = stamp
        self.stop_time = now
        self._to('stopping')
        return [('belt', False)]

    def _stopping(self, stamp, boxes, now):
        s = self.settings
        box = next((b for b in boxes if b.track_id == self.target), None)
        if box is not None:
            self.seen_stamp = stamp
        elif stamp - self.seen_stamp > s.lost_timeout:
            return self._fault(f'lost box {self.target} while stopping', now)
        if stamp - self.stop_stamp > s.settle_timeout:
            return self._fault(f'box {self.target} did not come to rest within {s.settle_timeout} s', now)
        if box is None or stamp - self.stop_stamp < s.settle_wait:
            return []
        if not box.velocity_valid or math.hypot(box.vx, box.vy) >= s.still_speed:
            self.samples = []
            return []
        self.samples = (self.samples + [box])[-s.still_frames:]
        if len(self.samples) < s.still_frames:
            return []
        xs, ys = [b.x for b in self.samples], [b.y for b in self.samples]
        if math.hypot(max(xs) - min(xs), max(ys) - min(ys)) > s.still_spread:
            return []
        held = measure(self.target, self.samples)
        half = half_extent_x(held)
        if held.x - half < s.zone_x_min or held.x + half > s.zone_x_max:
            return self._fault(f'box {self.target} stopped outside the pick zone (x {held.x:.3f})', now)
        self._to('holding')
        return [('held', held)]
