"""Follows boxes from frame to frame and estimates their velocity. Plain Python / NumPy (no ROS).

Each new measurement is matched to the nearest track (to its predicted or its last position, closest pairs first) whose
size is similar. Velocity is a least-squares line through the positions of the last `speed_window` seconds. All times
are the camera image time stamps.
"""
from collections import deque
from dataclasses import dataclass

import numpy as np


@dataclass
class TrackerSettings:
    match_distance: float = 0.08     # m; boxes with a 3 cm gap are at least 0.18 m apart centre to centre
    size_tolerance: float = 0.04     # m per side
    max_missed: float = 1.0          # s a track survives without a detection
    speed_window: float = 1.0        # s of history used for the velocity
    min_speed_span: float = 0.5      # s of history needed before the velocity is valid
    min_samples: int = 4


class Track:

    def __init__(self, track_id, stamp, box):
        self.id = track_id
        self.born = stamp
        self.history = deque()
        self.velocity = np.zeros(3)
        self.velocity_valid = False
        self.add(stamp, box, TrackerSettings())

    def add(self, stamp, box, settings):
        self.last_seen = stamp
        self.position = np.array([box.x, box.y, box.z])
        self.size = np.array([box.length, box.width, box.height])
        self.history.append((stamp, self.position))
        while self.history[0][0] < stamp - settings.speed_window - 1e-6:
            self.history.popleft()
        times = np.array([t for t, _ in self.history])
        # bool(): a numpy.bool_ in a ROS message bool field aborts the node
        self.velocity_valid = bool(len(times) >= settings.min_samples
                                   and times[-1] - times[0] >= settings.min_speed_span - 1e-6)
        if self.velocity_valid:
            positions = np.array([p for _, p in self.history])
            dt = times - times.mean()
            self.velocity = dt @ (positions - positions.mean(axis=0)) / (dt @ dt)
        else:
            self.velocity = np.zeros(3)

    def distance(self, stamp, position):
        """To the predicted or the last seen position, whichever is nearer (the belt may have stopped meanwhile)."""
        predicted = self.position + self.velocity * (stamp - self.last_seen)
        return min(np.linalg.norm(position - predicted), np.linalg.norm(position - self.position))


class Tracker:

    def __init__(self, settings=TrackerSettings()):
        self.settings = settings
        self.tracks = []
        self.next_id = 1
        self.stamp = None

    def update(self, stamp, boxes):
        """boxes: objects with x, y, z, length, width, height. Returns one Track per box, in the same order.
        A time stamp going backwards (simulation restarted) drops all tracks."""
        if self.stamp is not None and stamp <= self.stamp:
            if stamp == self.stamp:
                raise ValueError('two updates with the same time stamp')
            self.tracks = []
        self.stamp = stamp
        self.tracks = [t for t in self.tracks if stamp - t.last_seen <= self.settings.max_missed + 1e-6]
        pairs = []
        for i, box in enumerate(boxes):
            position, size = np.array([box.x, box.y, box.z]), np.array([box.length, box.width, box.height])
            for j, track in enumerate(self.tracks):
                distance = track.distance(stamp, position)
                if distance <= self.settings.match_distance and \
                        np.max(np.abs(size - track.size)) <= self.settings.size_tolerance:
                    pairs.append((distance, i, j))
        result, used = [None] * len(boxes), set()
        for _, i, j in sorted(pairs):
            if result[i] is None and j not in used:
                used.add(j)
                result[i] = self.tracks[j]
                result[i].add(stamp, boxes[i], self.settings)
        for i, box in enumerate(boxes):
            if result[i] is None:
                result[i] = Track(self.next_id, stamp, box)
                self.next_id += 1
                self.tracks.append(result[i])
        return result
