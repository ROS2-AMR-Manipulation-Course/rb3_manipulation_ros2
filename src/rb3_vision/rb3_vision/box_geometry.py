"""Finds boxes standing on a flat belt in a depth image and measures them. NumPy / OpenCV only (no ROS).

Method: depth pixels -> 3D points in the target frame -> keep points above the belt inside the belt area ->
group them on a top-down grid -> per group: top-face height, then the smallest rectangle around the top face.
Assumes flat-topped boxes that do not touch each other and a belt parallel to the target frame's x-y plane.
"""
from dataclasses import dataclass, field

import cv2
import numpy as np


@dataclass
class BeltArea:
    """The part of the target frame that is searched (m)."""
    belt_z: float = 0.55                 # height of the belt surface
    x_min: float = -0.70
    x_max: float = 0.70
    y_center: float = 0.70
    y_half_width: float = 0.23           # inside the guide rails
    min_height: float = 0.04             # lower points are belt / noise
    max_height: float = 0.40             # higher points are not packages
    # The guide rails' tops are min_height above the belt right at the side limits, so depth noise puts some of their
    # points into the area. Within rail_band of a side limit, points lower than rail_height are ignored (every package
    # is much taller, so a box against a rail keeps its higher points).
    rail_band: float = 0.012
    rail_height: float = 0.075


@dataclass
class DetectorSettings:
    cell: float = 0.005                  # top-down grid used to separate boxes
    min_points: int = 600                # smaller groups are ignored
    top_band: float = 0.02               # points this close to the top height form the top face
    trim_percent: float = 0.5            # outliers cut from each side before measuring
    min_fill: float = 0.80               # share of the rectangle covered by the top face; lower = not a single box
    edge_margin: float = 0.01            # a box closer than this to the end of the area is incomplete
    border_pixels: int = 3               # points this close to the image border: the camera cuts the object off
    cut_off_min_points: int = 30         # smaller groups are ignored altogether (noise)
    # A measured box must explain its whole group of points: more than this outside its footprint (grown by
    # outside_margin) means something else is there too (a touching or underlying box), so the group is unrecognised.
    outside_margin: float = 0.015
    outside_min_points: int = 30
    outside_share: float = 0.005
    overhang: float = 0.25               # how far past the area's ends points are still looked at
    square_tolerance: float = 0.02       # length - width below this: treated as square (yaw repeats every 90 deg)


@dataclass
class Box:
    x: float
    y: float
    z: float                             # centre of the box
    length: float                        # longer horizontal side
    width: float
    height: float
    yaw: float                           # rad, direction of the length side; (-pi/2, pi/2], squares (-pi/4, pi/4]
    fill: float
    points: int
    pixels: np.ndarray = field(repr=False, default=None)  # (N, 2) image coordinates u, v of the top face

    def corners_xy(self):
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        half = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]]) * [self.length / 2, self.width / 2]
        return half @ np.array([[c, s], [-s, c]]) + [self.x, self.y]


def depth_to_points(depth, fx, fy, cx, cy, transform):
    """depth: (H, W) metres along the optical axis. transform: 4x4, target <- optical frame.
    Returns (points (N, 3) in the target frame, pixels (N, 2) as u, v) for all valid depth values."""
    v, u = np.nonzero(np.isfinite(depth) & (depth > 0.0))
    d = depth[v, u].astype(np.float64)
    optical = np.stack(((u - cx) * d / fx, (v - cy) * d / fy, d), axis=1)
    return optical @ transform[:3, :3].T + transform[:3, 3], np.stack((u, v), axis=1)


def _extents(xy, angle, trim):
    """Trimmed side lengths and centre of the points' bounding rectangle at `angle`. The trimmed range of evenly
    spread points is scaled back to the full range."""
    c, s = np.cos(angle), np.sin(angle)
    local = xy @ np.array([[c, -s], [s, c]])
    low, high = np.percentile(local, [trim, 100.0 - trim], axis=0)
    size = (high - low) / (1.0 - 2.0 * trim / 100.0)
    centre = (low + high) / 2.0 @ np.array([[c, s], [-s, c]])
    return size, centre


def fit_rectangle(xy, trim):
    """(centre, size (a, b), angle of side a) of the smallest trimmed rectangle."""
    sample = xy[::max(1, len(xy) // 4000)]
    best = None
    for coarse_or_fine in (np.radians(np.arange(0.0, 90.0, 2.0)), None):
        angles = coarse_or_fine if coarse_or_fine is not None else best + np.radians(np.arange(-2.0, 2.01, 0.25))
        areas = [np.prod(_extents(sample, a, trim)[0]) for a in angles]
        best = angles[int(np.argmin(areas))]
    size, centre = _extents(xy, best, trim)
    return centre, size, best


def _wrap(angle, period):
    """angle in (-period/2, period/2]"""
    return -((-angle + period / 2.0) % period - period / 2.0)


@dataclass
class Region:
    """Bounds of the visible points of something that is not measured as a box (m, target frame)."""
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_max: float


def find_boxes(points, pixels, area, settings=DetectorSettings()):
    """Returns the complete boxes found in the belt area, sorted by x."""
    return analyse_belt(points, pixels, area, settings)[0]


def _bounds(p):
    return Region(float(p[:, 0].min()), float(p[:, 0].max()), float(p[:, 1].min()), float(p[:, 1].max()),
                  float(p[:, 2].max()))


def _measure(points, pixels, h, area, settings):
    """One group of points as a Box, or None when it is not explained by a single flat-topped box."""
    if len(points) < settings.min_points:
        return None
    top = np.percentile(h, 90)
    for _ in range(3):  # move onto the middle of the top face
        near = h[np.abs(h - top) < settings.top_band]
        if not len(near):
            return None
        top = np.median(near)
    face = np.nonzero(np.abs(h - top) < settings.top_band)[0]
    if len(face) < settings.min_points:
        return None
    xy = points[face, :2]
    centre, (a, b), angle = fit_rectangle(xy, settings.trim_percent)
    if b > a:
        a, b, angle = b, a, angle + np.pi / 2.0
    covered = len(np.unique(np.floor(xy / (2 * settings.cell)).astype(np.int64), axis=0)) * (2 * settings.cell) ** 2
    fill = min(1.0, covered / max(a * b, 1e-9))
    if fill < settings.min_fill:
        return None
    c, s = np.cos(angle), np.sin(angle)
    local = (points[:, :2] - centre) @ np.array([[c, -s], [s, c]])  # the whole group, sides included
    outside = np.count_nonzero((np.abs(local[:, 0]) > a / 2 + settings.outside_margin)
                               | (np.abs(local[:, 1]) > b / 2 + settings.outside_margin))
    if outside > max(settings.outside_min_points, settings.outside_share * len(points)):
        return None
    period = np.pi / 2.0 if a - b < settings.square_tolerance else np.pi
    return Box(x=float(centre[0]), y=float(centre[1]), z=float(area.belt_z + top / 2.0), length=float(a),
               width=float(b), height=float(top), yaw=float(_wrap(angle, period)), fill=float(fill),
               points=int(len(face)), pixels=pixels[face])


def analyse_belt(points, pixels, area, settings=DetectorSettings(), image_size=None):
    """(complete boxes sorted by x, cut-off Regions, unrecognised Regions). Every group of at least cut_off_min_points
    points ends up in exactly one of the three. A group is cut off when it reaches an end of the searched area or, with
    image_size (width, height), the image border; it is unrecognised when it is not a single flat-topped box."""
    low_x, high_x = area.x_min - settings.overhang, area.x_max + settings.overhang
    h = points[:, 2] - area.belt_z
    keep = ((h > area.min_height) & (h < area.max_height)
            & (points[:, 0] >= low_x) & (points[:, 0] <= high_x)
            & (np.abs(points[:, 1] - area.y_center) <= area.y_half_width))
    keep &= (np.abs(points[:, 1] - area.y_center) <= area.y_half_width - area.rail_band) | (h >= area.rail_height)
    points, pixels, h = points[keep], pixels[keep], h[keep]
    if len(points) < settings.cut_off_min_points:
        return [], [], []
    cells = np.floor((points[:, :2] - [low_x, area.y_center - area.y_half_width]) / settings.cell).astype(np.int32)
    grid = np.zeros(cells.max(axis=0)[::-1] + 1, np.uint8)
    grid[cells[:, 1], cells[:, 0]] = 1
    count, labels = cv2.connectedComponents(grid, connectivity=8)
    group_of_point = labels[cells[:, 1], cells[:, 0]]

    boxes, cut_off, unrecognised = [], [], []
    for group in range(1, count):
        index = np.nonzero(group_of_point == group)[0]
        if len(index) < settings.cut_off_min_points:
            continue
        # The area end is judged without the outermost points (single depth outliers reach past a box's edge), but only
        # when the exact image-border check below is possible too: without image_size every point counts. The reported
        # bounds always use all points.
        x = points[index, 0]
        trim = settings.trim_percent if image_size is not None else 0.0
        low, high = np.percentile(x, [trim, 100.0 - trim])
        cut = bool(low < area.x_min + settings.edge_margin or high > area.x_max - settings.edge_margin)
        if image_size is not None:
            u, v = pixels[index, 0], pixels[index, 1]
            border = settings.border_pixels
            cut = cut or bool(u.min() < border or u.max() >= image_size[0] - border
                              or v.min() < border or v.max() >= image_size[1] - border)
        if cut:  # checked first: a cut-off object is never measured
            cut_off.append(_bounds(points[index]))
            continue
        box = _measure(points[index], pixels[index], h[index], area, settings)
        if box is None:
            unrecognised.append(_bounds(points[index]))
        else:
            boxes.append(box)
    return (sorted(boxes, key=lambda bx: bx.x), sorted(cut_off, key=lambda r: r.x_min),
            sorted(unrecognised, key=lambda r: r.x_min))


def classify(box, classes, tolerance):
    """Name of the class whose length, width and height all lie within `tolerance` of the box, else 'unknown'.
    classes: {name: (length, width, height)}."""
    measured = np.array([box.length, box.width, box.height])
    errors = {n: np.max(np.abs(measured - [max(s[0], s[1]), min(s[0], s[1]), s[2]])) for n, s in classes.items()}
    name = min(errors, key=errors.get, default=None)
    return name if name is not None and errors[name] <= tolerance else 'unknown'


def in_zone(box, x_min, x_max):
    """True when the whole footprint lies between x_min and x_max."""
    xs = box.corners_xy()[:, 0]
    return bool(xs.min() >= x_min and xs.max() <= x_max)
