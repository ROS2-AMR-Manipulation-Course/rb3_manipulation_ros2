#!/usr/bin/env python3
"""Measures boxes on the conveyor from the overhead depth camera. Reads camera topics and TF only; it never commands
a robot. Parameters: config/box_detector.yaml.

Publishes (in `target_frame`):
  /vision/boxes               vision_msgs/Detection3DArray  bbox: centre, yaw, size x=length y=width z=height;
                              results[0].hypothesis: class_id (small/medium/large/unknown), score = rectangle fill
                              (a shape check, not a probability); `id` = tracking ID
  /vision/tracked_boxes       rb3_vision_msgs/TrackedBoxArray  the same boxes with tracking ID, velocity and age, and in
                              `cut_off` what the camera sees only partly and in `unrecognised` what is not a single box
                              (neither is ever listed as a box)
  /vision/boxes_in_pick_zone  the same, only boxes lying completely inside the pick zone
  /vision/box_markers         visualization_msgs/MarkerArray
  /vision/debug_image         sensor_msgs/Image  colour image with the measured top faces marked
"""
import cv2
import numpy as np
import rclpy
import tf2_ros
from rb3_vision.box_geometry import BeltArea, DetectorSettings, analyse_belt, classify, depth_to_points, in_zone
from rb3_vision.box_tracker import Tracker, TrackerSettings
from rclpy.node import Node
from rb3_vision_msgs.msg import BeltRegion, TrackedBox, TrackedBoxArray
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray


def matrix(transform):
    t, q = transform.translation, transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = [t.x, t.y, t.z]
    return m


def depth_metres(msg):
    """sensor_msgs/Image depth: 32FC1 in metres (Gazebo) or 16UC1 in millimetres (RealSense)."""
    types = {'32FC1': (np.float32, 1.0), '16UC1': (np.uint16, 0.001)}
    if msg.encoding not in types:
        raise ValueError(f'unsupported depth encoding {msg.encoding}')
    dtype, scale = types[msg.encoding]
    dtype = np.dtype(dtype).newbyteorder('>' if msg.is_bigendian else '<')
    data = np.frombuffer(bytes(msg.data), dtype=dtype).reshape(msg.height, msg.step // dtype.itemsize)
    return data[:, :msg.width].astype(np.float32) * scale


class BoxDetector(Node):

    def __init__(self):
        super().__init__('box_detector')
        p = self.declare_parameter
        self.frame = p('target_frame', 'link0').value
        self.area = BeltArea(**{k: float(p(f'belt.{k}', getattr(BeltArea, k)).value)
                                for k in ('belt_z', 'x_min', 'x_max', 'y_center', 'y_half_width',
                                          'min_height', 'max_height', 'rail_band', 'rail_height')})
        self.settings = DetectorSettings()
        self.zone = (float(p('pick_zone.x_min', -0.25).value), float(p('pick_zone.x_max', 0.25).value))
        self.tolerance = float(p('class_tolerance', 0.025).value)
        names = p('class_names', ['small', 'medium', 'large']).value
        defaults = {'small': [0.15, 0.15, 0.15], 'medium': [0.25, 0.20, 0.20], 'large': [0.35, 0.25, 0.25]}
        self.classes = {n: tuple(p(f'classes.{n}', defaults.get(n, [0.0, 0.0, 0.0])).value) for n in names}
        self.tracker = Tracker(TrackerSettings(**{k: type(getattr(TrackerSettings, k))(
            p(f'tracker.{k}', getattr(TrackerSettings, k)).value) for k in TrackerSettings.__dataclass_fields__}))
        self.period = 1.0 / float(p('max_rate', 10.0).value)
        self.last = None
        self.info = None
        self.color = None
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)
        self.pub = self.create_publisher(Detection3DArray, '/vision/boxes', 10)
        self.pub_zone = self.create_publisher(Detection3DArray, '/vision/boxes_in_pick_zone', 10)
        self.pub_tracks = self.create_publisher(TrackedBoxArray, '/vision/tracked_boxes', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/vision/box_markers', 10)
        self.pub_debug = self.create_publisher(Image, '/vision/debug_image', 2)
        self.create_subscription(CameraInfo, '/camera/color/camera_info',
                                 lambda m: setattr(self, 'info', m), qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/color/image_raw',
                                 lambda m: setattr(self, 'color', m), qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', self.on_depth,
                                 qos_profile_sensor_data)

    def on_depth(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last is not None and stamp == self.last:
            return  # the same image again
        if self.info is None or (self.last is not None and 0.0 < stamp - self.last < self.period):
            return
        try:
            transform = self.tf.lookup_transform(self.frame, msg.header.frame_id, rclpy.time.Time())
        except tf2_ros.TransformException as error:
            self.get_logger().warn(f'waiting for TF: {error}', throttle_duration_sec=5.0)
            return
        self.last = stamp
        k = self.info.k
        points, pixels = depth_to_points(depth_metres(msg), k[0], k[4], k[2], k[5], matrix(transform.transform))
        boxes, cut_off, unrecognised = analyse_belt(points, pixels, self.area, self.settings, (msg.width, msg.height))
        self.publish(msg.header.stamp, boxes, self.tracker.update(stamp, boxes), cut_off, unrecognised)

    def publish(self, stamp, boxes, tracks, cut_off, unrecognised):
        every, zone, markers, tracked = Detection3DArray(), Detection3DArray(), MarkerArray(), TrackedBoxArray()
        for out in (every, zone, tracked):
            out.header.stamp, out.header.frame_id = stamp, self.frame
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        names = []
        for i, (box, track) in enumerate(zip(boxes, tracks)):
            name = classify(box, self.classes, self.tolerance)
            inside = in_zone(box, *self.zone)
            names.append(f'#{track.id} {name}{" [pick zone]" if inside else ""}')
            d = Detection3D()
            d.header = every.header
            d.id = str(track.id)
            d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.center.position.z = box.x, box.y, box.z
            d.bbox.center.orientation.z = float(np.sin(box.yaw / 2))
            d.bbox.center.orientation.w = float(np.cos(box.yaw / 2))
            d.bbox.size.x, d.bbox.size.y, d.bbox.size.z = box.length, box.width, box.height
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id, h.hypothesis.score = name, box.fill
            h.pose.pose = d.bbox.center
            d.results.append(h)
            every.detections.append(d)
            item = TrackedBox(track_id=track.id, detection=d, velocity_valid=track.velocity_valid,
                              age=float(track.last_seen - track.born), in_pick_zone=inside)
            item.velocity.x, item.velocity.y, item.velocity.z = (float(v) for v in track.velocity)
            tracked.boxes.append(item)
            if inside:
                zone.detections.append(d)
            markers.markers.extend(self.markers(every.header, i, d, name, track, inside))
        tracked.cut_off, tracked.unrecognised = ([BeltRegion(**vars(r)) for r in found]
                                                 for found in (cut_off, unrecognised))
        self.pub.publish(every)
        self.pub_zone.publish(zone)
        self.pub_tracks.publish(tracked)
        self.pub_markers.publish(markers)
        if self.color is not None and self.color.encoding == 'rgb8' and self.pub_debug.get_subscription_count():
            self.publish_debug(boxes, names)

    @staticmethod
    def markers(header, i, detection, name, track, inside):
        box = detection.bbox
        cube, text = Marker(), Marker()
        for m, kind, ns in ((cube, Marker.CUBE, 'box'), (text, Marker.TEXT_VIEW_FACING, 'label')):
            m.header, m.ns, m.id, m.type = header, ns, i, kind
        cube.pose, cube.scale = detection.bbox.center, detection.bbox.size
        cube.color.r, cube.color.g, cube.color.b, cube.color.a = (0.1, 0.9, 0.2, 0.5) if inside else (0.9, 0.7, 0.1, 0.5)
        text.pose.position.x, text.pose.position.y = box.center.position.x, box.center.position.y
        text.pose.position.z = box.center.position.z + box.size.z / 2 + 0.08
        text.scale.z = 0.04
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        speed = f'  {track.velocity[0]:+.2f} m/s' if track.velocity_valid else ''
        text.text = f'#{track.id} {name} {box.size.x:.2f} x {box.size.y:.2f} x {box.size.z:.2f}{speed}'
        return [cube, text]

    def publish_debug(self, boxes, names):
        msg = self.color
        image = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step // 3, 3).copy()
        for box, name in zip(boxes, names):
            hull = cv2.convexHull(box.pixels.astype(np.int32))
            cv2.polylines(image, [hull], True, (0, 255, 0), 2)
            u, v = hull[:, 0, :].min(axis=0)
            cv2.putText(image, f'{name} {box.length:.2f}x{box.width:.2f}x{box.height:.2f}', (int(u), max(15, int(v) - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1, cv2.LINE_AA)
        out = Image()
        out.header, out.height, out.width, out.encoding = msg.header, msg.height, msg.width, 'rgb8'
        out.step, out.data = msg.width * 3, image[:, :msg.width].tobytes()
        self.pub_debug.publish(out)


def main():
    rclpy.init()
    node = BoxDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():  # a real error; otherwise Ctrl+C invalidated the context while a message was being published
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
