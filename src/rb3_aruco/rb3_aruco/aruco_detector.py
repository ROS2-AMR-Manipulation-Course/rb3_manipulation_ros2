"""ArUco detector: color image + camera_info -> marker poses.

Publishes
  /aruco/markers      geometry_msgs/PoseArray   marker poses in `target_frame` (default link0)
  /aruco/ids          std_msgs/Int32MultiArray  ids, same order as the poses
  /aruco/debug_image  sensor_msgs/Image         input with detected markers drawn
  TF                  aruco_<id> (parent: camera optical frame)
Pose convention: marker frame z points out of the marker face, x along its first corner edge (OpenCV).
"""
import cv2
import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Pose, PoseArray, TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32MultiArray


# OpenCV drops one of two candidates closer than this fraction of the perimeter (default 0.05). A marker printed on a
# plate (white margin, plate outline just outside the black square) gets dropped in favour of the outline, which does not decode.
MIN_MARKER_DISTANCE_RATE = 0.02


def rot_to_quat(R):
    """3x3 rotation -> (x, y, z, w)."""
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0] * 4
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


def quat_to_rot(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class ArucoDetector(Node):
    def __init__(self):
        super().__init__("aruco_detector")
        self.declare_parameter("image_topic", "/camera/color/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/color/camera_info")
        self.declare_parameter("dictionary", "DICT_4X4_50")
        self.declare_parameter("marker_length", 0.045)  # side of the black square, metres
        self.declare_parameter("target_frame", "link0")
        self.declare_parameter("publish_debug_image", True)
        # >1: detect on an enlarged image (corners are scaled back); helps when markers are only ~20 px wide. 1.0 disables it.
        self.declare_parameter("upscale", 1.0)

        self.length = float(self.get_parameter("marker_length").value)
        self.target = self.get_parameter("target_frame").value
        self.upscale = float(self.get_parameter("upscale").value)
        self.debug = bool(self.get_parameter("publish_debug_image").value)
        dict_id = getattr(cv2.aruco, self.get_parameter("dictionary").value)
        aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
        if hasattr(cv2.aruco, "ArucoDetector"):  # OpenCV >= 4.7
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            params.minMarkerDistanceRate = MIN_MARKER_DISTANCE_RATE
            det = cv2.aruco.ArucoDetector(aruco_dict, params)
            self.detect = det.detectMarkers
        else:  # OpenCV 4.6 (Ubuntu 24.04)
            params = cv2.aruco.DetectorParameters_create()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            params.minMarkerDistanceRate = MIN_MARKER_DISTANCE_RATE
            self.detect = lambda g: cv2.aruco.detectMarkers(g, aruco_dict, parameters=params)
        h = self.length / 2.0
        # corner order returned by OpenCV: top-left, top-right, bottom-right, bottom-left
        self.obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float32)

        self.K = self.D = None
        self.tf_buf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
        self.tf_pub = tf2_ros.TransformBroadcaster(self)
        self.pose_pub = self.create_publisher(PoseArray, "/aruco/markers", 10)
        self.ids_pub = self.create_publisher(Int32MultiArray, "/aruco/ids", 10)
        self.dbg_pub = self.create_publisher(Image, "/aruco/debug_image", 1)
        self.create_subscription(CameraInfo, self.get_parameter("camera_info_topic").value, self.on_info, 1)
        self.create_subscription(Image, self.get_parameter("image_topic").value, self.on_image, qos_profile_sensor_data)

    def on_info(self, msg):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.D = np.array(msg.d, dtype=np.float64) if len(msg.d) else np.zeros(5)

    def on_image(self, msg):
        if self.K is None:
            return
        if msg.encoding not in ("rgb8", "bgr8"):
            self.get_logger().warn(f"unsupported encoding {msg.encoding}", throttle_duration_sec=5.0)
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        bgr = img[:, :, ::-1].copy() if msg.encoding == "rgb8" else img.copy()
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        if self.upscale != 1.0:
            gray = cv2.resize(gray, None, fx=self.upscale, fy=self.upscale, interpolation=cv2.INTER_CUBIC)
        corners, ids, _ = self.detect(gray)
        corners = tuple((c + 0.5) / self.upscale - 0.5 for c in corners)  # back to original pixels (pixel-centre convention)
        if ids is not None:  # keep one detection per id (the largest) if the same marker is found twice
            best = {}
            for k, (c, mid) in enumerate(zip(corners, ids.flatten())):
                area = cv2.contourArea(c.reshape(4, 2).astype(np.float32))
                if mid not in best or area > best[mid][0]:
                    best[mid] = (area, k)
            keep = sorted(k for _, k in best.values())
            corners = tuple(corners[k] for k in keep)
            ids = ids[keep]

        arr = PoseArray()
        arr.header.stamp = msg.header.stamp
        arr.header.frame_id = self.target
        id_list, tfs = [], []
        if ids is not None:
            R_t = None
            try:  # camera -> target transform, latest available (static camera, so latest is fine)
                t = self.tf_buf.lookup_transform(self.target, msg.header.frame_id, rclpy.time.Time()).transform
                R_t = quat_to_rot(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)
                p_t = np.array([t.translation.x, t.translation.y, t.translation.z])
            except tf2_ros.TransformException as e:
                self.get_logger().warn(f"no TF {self.target} <- {msg.header.frame_id}: {e}", throttle_duration_sec=5.0)
            for c, mid in zip(corners, ids.flatten()):
                ok, rvec, tvec = cv2.solvePnP(self.obj, c.reshape(4, 2), self.K, self.D,
                                              flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if not ok:
                    continue
                R_c, _ = cv2.Rodrigues(rvec)
                q = rot_to_quat(R_c)
                tf = TransformStamped()
                tf.header.stamp = msg.header.stamp
                tf.header.frame_id = msg.header.frame_id
                tf.child_frame_id = f"aruco_{int(mid)}"
                tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, tvec.flatten())
                tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = q
                tfs.append(tf)
                id_list.append(int(mid))
                if R_t is not None:
                    pos = R_t @ tvec.flatten() + p_t
                    qt = rot_to_quat(R_t @ R_c)
                    pose = Pose()
                    pose.position.x, pose.position.y, pose.position.z = map(float, pos)
                    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = qt
                    arr.poses.append(pose)
                if self.debug:
                    cv2.drawFrameAxes(bgr, self.K, self.D, rvec, tvec, self.length * 0.75)
            if self.debug:
                cv2.aruco.drawDetectedMarkers(bgr, corners, ids)
        if tfs:
            self.tf_pub.sendTransform(tfs)
        self.pose_pub.publish(arr)
        self.ids_pub.publish(Int32MultiArray(data=id_list if arr.poses else []))
        if self.debug:
            out = Image()
            out.header = msg.header
            out.height, out.width, out.encoding = msg.height, msg.width, "bgr8"
            out.step = msg.width * 3
            out.data = bgr.tobytes()
            self.dbg_pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(ArucoDetector())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
