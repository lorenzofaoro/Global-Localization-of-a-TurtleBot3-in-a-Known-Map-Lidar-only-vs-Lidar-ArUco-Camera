"""Camera extension: ArUco markers in the corners to remove the ambiguity between corners.

In every corner the lidar sees two perpendicular walls, the same in all four corners:
AMCL can converge in the wrong corner. Here every corner has an ArUco marker with
a different ID (config/aruco_markers.yaml), so seeing one is enough to know
"which corner I am in". The inner obstacles remain visible to the lidar only.

For every image the node:
  1. detects the markers with cv2.aruco;
  2. estimates the pose of the marker with respect to the camera (solvePnP, IPPE_SQUARE
     method) and inverts the chain of transforms to get the robot pose in the map:
        T_map_base = T_map_marker * inv(T_cam_marker) * inv(T_base_cam)
     (T_base_cam comes from the static TF published by robot_state_publisher);
  3. refines the pose with the "robot on the floor" constraint: only (x, y, yaw), minimising
     the reprojection error of the 4 corners (Levenberg-Marquardt). From far away
     solvePnP alone can be wrong by metres; with the constraint the error stays below
     1 m at 6 m;
  4. discards estimates with a high reprojection error or a marker too far away
     and accepts an estimate only if N consecutive images give the same pose;
  5. decides whether to correct AMCL by publishing /initialpose ('tiebreak' mode):
       - AMCL not converged yet (large covariance)        -> start from the camera pose;
       - AMCL converged but far from the camera pose       -> wrong corner, correction;
       - AMCL converged and in agreement                   -> do nothing, precision
                                                              stays with the lidar.
In 'monitor' mode it never publishes /initialpose: it only prints the comparison
(useful for the "lidar only" versus "lidar + camera" comparison in the report).
Accepted estimates are always published on /aruco/pose (visible in RViz).
"""
import math
import os
import time
from collections import deque

import cv2
import numpy as np
import yaml

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener


# ---------------------------------------------------------------- geometry functions
def transform(R, t):
    """Homogeneous 4x4 matrix from a 3x3 rotation and a translation."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.ravel(t)
    return T


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def quat_to_rot(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


# Axes of the OpenCV "marker" frame expressed in the frame of the panel in Gazebo
# (panel: x = normal toward the room, y = right of the viewer, z = up).
# OpenCV: x_marker = right, y_marker = up, z_marker = out of the marker.
MARKER_IN_PANEL = np.array([[0.0, 0.0, 1.0],
                            [1.0, 0.0, 0.0],
                            [0.0, 1.0, 0.0]])


def marker_in_map(x, y, z, yaw):
    """T_map_marker for a marker with centre (x, y, z) and normal oriented as yaw."""
    return transform(rot_z(yaw) @ MARKER_IN_PANEL, (x, y, z))


def marker_corners_in_map(T_map_marker, marker_len):
    """Marker corners in the map, in cv2.aruco order (top left, then clockwise)."""
    h = marker_len / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])
    return obj, (T_map_marker[:3, :3] @ obj.T).T + T_map_marker[:3, 3]


def project(pose, pts_map, K, T_base_cam):
    """Projects map points into the image with the robot in pose = (x, y, yaw)."""
    T_map_cam = transform(rot_z(pose[2]), (pose[0], pose[1], 0.0)) @ T_base_cam
    T_cam_map = np.linalg.inv(T_map_cam)
    pc = (T_cam_map[:3, :3] @ pts_map.T).T + T_cam_map[:3, 3]
    uv = (K @ pc.T).T
    return uv[:, :2] / uv[:, 2:3], pc[:, 2]


def refine_planar(pose, img, pts_map, K, T_base_cam, iters=40):
    """Levenberg-Marquardt on (x, y, yaw): the robot is on the floor, so 3 unknowns
    instead of the 6 of solvePnP, with 8 equations (4 corners x 2 coordinates).
    Returns (pose, RMS reprojection error in pixels)."""
    def residual(q):
        uv, depth = project(q, pts_map, K, T_base_cam)
        if np.any(depth <= 0.05):
            return None
        return (uv - img).ravel()

    p = np.array(pose, dtype=float)
    r = residual(p)
    if r is None:
        return p, float('inf')
    lam, eps = 1e-3, np.array([1e-4, 1e-4, 1e-5])
    for _ in range(iters):
        J = np.empty((8, 3))
        for j in range(3):
            dp = np.zeros(3)
            dp[j] = eps[j]
            rj = residual(p + dp)
            if rj is None:
                return p, float('inf')
            J[:, j] = (rj - r) / eps[j]
        A, g = J.T @ J, J.T @ r
        improved = False
        while lam < 1e8:
            step = -np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9), g)
            r_new = residual(p + step)
            if r_new is not None and r_new @ r_new < r @ r:
                p, r, lam, improved = p + step, r_new, max(lam / 10, 1e-7), True
                break
            lam *= 10
        if not improved or np.abs(step).max() < 1e-6:
            break
    return p, float(np.sqrt(np.mean(r.reshape(4, 2) ** 2) * 2))


def estimate_robot_pose(corners, marker_len, K, D, T_map_marker, T_base_cam):
    """Robot pose (x, y, yaw) from a detected marker, RMS error [px] and distance [m].

    1. solvePnP (IPPE_SQUARE) gives up to 2 solutions with 6 degrees of freedom.
       5 more starting poses are added, derived from apparent distance and bearing.
       From far away they are imprecise: the marker is small and its tilt is poorly
       estimated (at 5 m even 1 m of error).
    2. Each starting pose, projected on the (x, y, yaw) plane, is the starting point for
       refine_planar, which uses the "robot on the floor" constraint and the known height
       of camera and marker. The solution with the smallest reprojection error is kept."""
    obj, pts_map = marker_corners_in_map(T_map_marker, marker_len)
    img = np.asarray(corners, dtype=np.float64).reshape(4, 2)
    if D is not None and np.any(D):
        img = cv2.undistortPoints(img.reshape(-1, 1, 2), K, D, P=K).reshape(4, 2)
    n, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj.astype(np.float32), img.astype(np.float32),
                                            K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    starts = []
    for i in range(n):
        R, _ = cv2.Rodrigues(rvecs[i])
        T_map_base = T_map_marker @ np.linalg.inv(transform(R, tvecs[i])) @ np.linalg.inv(T_base_cam)
        starts.append((T_map_base[0, 3], T_map_base[1, 3],
                       math.atan2(T_map_base[1, 0], T_map_base[0, 0])))
    # More starting points, independent of solvePnP: robot at the distance estimated
    # from the apparent size of the marker, on directions at -45..45 deg from the normal.
    side = np.mean([np.linalg.norm(img[i] - img[(i + 1) % 4]) for i in range(4)])
    d0 = K[0, 0] * marker_len / max(side, 1.0)
    bearing = math.atan2(K[0, 2] - img[:, 0].mean(), K[0, 0])  # marker on the left = bearing > 0
    mx, my = T_map_marker[0, 3], T_map_marker[1, 3]
    normal = math.atan2(T_map_marker[1, 2], T_map_marker[0, 2])  # z axis of the marker
    for a in np.radians([-45, -20, 0, 20, 45]):
        x0, y0 = mx + d0 * math.cos(normal + a), my + d0 * math.sin(normal + a)
        starts.append((x0, y0, math.atan2(my - y0, mx - x0) - bearing))
    best = None
    for start in starts:
        pose, rms = refine_planar(start, img, pts_map, K, T_base_cam)
        if best is None or rms < best[1]:
            best = (pose, rms)
    pose, rms = best
    dist = math.hypot(pose[0] - T_map_marker[0, 3], pose[1] - T_map_marker[1, 3])
    return (pose[0], pose[1], math.atan2(math.sin(pose[2]), math.cos(pose[2]))), rms, dist


def make_detector(dict_name):
    """cv2.aruco changed API in 4.7: Ubuntu 24.04 has 4.6 (old API)."""
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    new_api = hasattr(cv2.aruco, 'ArucoDetector')
    params = cv2.aruco.DetectorParameters() if new_api else cv2.aruco.DetectorParameters_create()
    # Adaptive threshold windows from 3 to 23 px in steps of 4 (default: 3, 13, 23).
    # Small windows are needed for far markers (5-6 m), which take ~30 px
    # with a white border of only 5 px: with the default windows they are not found.
    params.adaptiveThreshWinSizeMin = 3
    params.adaptiveThreshWinSizeMax = 23
    params.adaptiveThreshWinSizeStep = 4
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX  # sub-pixel corners
    if new_api:
        detector = cv2.aruco.ArucoDetector(dictionary, params)
        return lambda gray: detector.detectMarkers(gray)[:2]
    return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)[:2]


def image_to_gray(msg):
    """sensor_msgs/Image -> grayscale image (without cv_bridge)."""
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    if msg.encoding in ('rgb8', 'bgr8'):
        img = buf[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        code = cv2.COLOR_RGB2GRAY if msg.encoding == 'rgb8' else cv2.COLOR_BGR2GRAY
        return cv2.cvtColor(img, code)
    if msg.encoding == 'mono8':
        return buf[:, :msg.width].copy()
    raise ValueError(f'unsupported encoding: {msg.encoding}')


# ---------------------------------------------------------------- node
class ArucoLocalizer(Node):
    def __init__(self):
        super().__init__('aruco_localizer')
        default_cfg = os.path.join(get_package_share_directory('robot_localizer'),
                                   'config', 'aruco_markers.yaml')
        self.declare_parameter('markers_file', default_cfg)
        self.declare_parameter('mode', 'tiebreak')           # 'tiebreak' or 'monitor'
        self.declare_parameter('camera_frame', 'camera_rgb_optical_frame')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('max_range', 4.5)             # [m] farther markers are discarded (960x720)
        self.declare_parameter('min_side_px', 14.0)          # minimum marker side in pixels
        self.declare_parameter('max_rms', 1.5)               # [px] maximum reprojection error
        self.declare_parameter('confirm', 2)                 # consecutive consistent images
        self.declare_parameter('converged_sigma', 0.5)       # [m] AMCL "converged" below this
        self.declare_parameter('disagree_dist', 1.5)         # [m] beyond this: AMCL is wrong
        self.declare_parameter('disagree_yaw_deg', 60.0)
        self.declare_parameter('cooldown', 3.0)              # [s] between two /initialpose
        self.declare_parameter('stats_period', 5.0)          # [s] diagnostic summary
        self.declare_parameter('debug_image', '/tmp/aruco_debug.png')  # '' = disabled
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        with open(p('markers_file')) as f:
            cfg = yaml.safe_load(f)
        self.marker_len = float(cfg['marker_length'])
        self.markers = {int(k): marker_in_map(*v) for k, v in cfg['markers'].items()}
        self.detect = make_detector(cfg.get('dictionary', 'DICT_4X4_50'))
        self.mode = p('mode')
        self.camera_frame, self.base_frame = p('camera_frame'), p('base_frame')
        self.max_range, self.min_side = p('max_range'), p('min_side_px')
        self.max_rms = p('max_rms')
        self.confirm, self.conv_sigma = int(p('confirm')), p('converged_sigma')
        self.dis_dist, self.dis_yaw = p('disagree_dist'), math.radians(p('disagree_yaw_deg'))
        self.cooldown = p('cooldown')

        self.K = self.D = None
        self.T_base_cam = None
        self.amcl = None                 # (x, y, yaw, sigma)
        self.history = deque(maxlen=self.confirm)
        self.last_pub = 0.0
        self.last_log = 0.0
        self.n_pub = 0
        # diagnostic counters, printed every stats_period seconds
        self.stats = dict(images=0, with_marker=0, ids_seen=set(), rejected_side=0,
                          rejected_rms=0, rejected_dist=0, estimates=0, inconsistent=0)
        self.debug_image = p('debug_image')
        self.last_debug = 0.0
        self.create_timer(p('stats_period'), self.print_stats)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        amcl_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_info, 10)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_amcl, amcl_qos)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'aruco/pose', 10)
        self.get_logger().info(
            f'Markers loaded: {sorted(self.markers)} (side {self.marker_len} m), mode {self.mode}')

    # ---- callbacks
    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.D = np.array(msg.d if len(msg.d) else [0.0] * 5, dtype=np.float64)
            self.get_logger().info(f'Camera calibration: fx={self.K[0, 0]:.1f} '
                                   f'cx={self.K[0, 2]:.1f} cy={self.K[1, 2]:.1f}')

    def on_amcl(self, msg):
        q = msg.pose.pose.orientation
        c = msg.pose.covariance
        self.amcl = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                     math.sqrt(max(c[0], 0.0) + max(c[7], 0.0)))

    def base_to_camera(self):
        """T_base_cam from the static TF (read only once)."""
        if self.T_base_cam is None:
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, self.camera_frame, Time())
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'TF {self.base_frame}->{self.camera_frame} not ready: {e}',
                                       throttle_duration_sec=5.0)
                return None
            t, r = tf.transform.translation, tf.transform.rotation
            self.T_base_cam = transform(quat_to_rot(r.x, r.y, r.z, r.w), (t.x, t.y, t.z))
        return self.T_base_cam

    def on_image(self, msg):
        if self.K is None or self.base_to_camera() is None:
            return
        gray = image_to_gray(msg)
        corners, ids = self.detect(gray)
        st = self.stats
        st['images'] += 1
        if ids is not None and len(ids):
            st['with_marker'] += 1
            st['ids_seen'].update(int(i) for i in ids.ravel())
        self.save_debug(gray, corners, ids)
        best = None
        if ids is not None:
            for c, mid in zip(corners, ids.ravel()):
                mid = int(mid)
                if mid not in self.markers:
                    continue
                pts = c.reshape(4, 2)
                side = min(np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4))
                if side < self.min_side:
                    st['rejected_side'] += 1
                    continue
                (x, y, yaw), rms, dist = estimate_robot_pose(
                    pts, self.marker_len, self.K, self.D, self.markers[mid], self.T_base_cam)
                if rms > self.max_rms:
                    st['rejected_rms'] += 1
                    continue
                if dist > self.max_range:
                    st['rejected_dist'] += 1
                    continue
                st['estimates'] += 1
                self.get_logger().info(
                    f'marker {mid}: side {side:.0f} px, rms {rms:.2f} px, distance {dist:.1f} m '
                    f'-> robot ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg)')
                if best is None or dist < best[1][3]:   # closest marker = most precise
                    best = (mid, (x, y, yaw, dist))
        if best is None:
            self.history.clear()
            return
        mid, (x, y, yaw, dist) = best
        self.history.append((x, y, yaw, dist))
        if len(self.history) < self.confirm:
            return
        if not self.consistent():
            self.stats['inconsistent'] += 1
            return
        self.decide(msg.header.stamp, mid, x, y, yaw, dist)

    def consistent(self):
        """The last N estimates must give the same POSITION. The yaw is not compared:
        while the robot rotates on the spot it really changes from one image to the next
        (at 2 images/s and 0.5 rad/s that is ~15 degrees), while the position stays still."""
        x0, y0, _, d0 = self.history[-1]
        tol = 0.15 + 0.06 * d0
        return all(math.hypot(x - x0, y - y0) < tol for x, y, _, _ in self.history)

    def print_stats(self):
        st = self.stats
        self.get_logger().info(
            f'[diagnostics] images {st["images"]}, with marker {st["with_marker"]} '
            f'(IDs {sorted(st["ids_seen"])}), rejected: side {st["rejected_side"]}, '
            f'rms {st["rejected_rms"]}, distance {st["rejected_dist"]}; good estimates {st["estimates"]}, '
            f'inconsistent {st["inconsistent"]}, /initialpose {self.n_pub}')
        for k in st:
            st[k] = set() if k == 'ids_seen' else 0

    def save_debug(self, gray, corners, ids):
        """Every 3 s saves the latest image (with the detected markers drawn) for checking."""
        now = time.monotonic()
        if not self.debug_image or now - self.last_debug < 3.0:
            return
        self.last_debug = now
        img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        if ids is not None and len(ids):
            cv2.aruco.drawDetectedMarkers(img, corners, ids)
        cv2.imwrite(self.debug_image, img)

    # ---- decision
    def decide(self, stamp, mid, x, y, yaw, dist):
        sigma = 0.05 + 0.06 * dist         # the estimate gets worse with distance (offline test)
        sigma_yaw = math.radians(8) + 0.02 * dist
        self.publish(self.pose_pub, stamp, x, y, yaw, sigma, sigma_yaw)

        now = time.monotonic()
        if self.amcl is None or self.amcl[3] > self.conv_sigma:
            reason = 'AMCL not converged yet'
        else:
            ax, ay, ayaw, asig = self.amcl
            err = math.hypot(ax - x, ay - y)
            eyaw = abs(angle_diff(ayaw, yaw))
            if err > max(self.dis_dist, 3 * sigma) or eyaw > self.dis_yaw:
                reason = (f'AMCL disagrees ({err:.2f} m, {math.degrees(eyaw):.0f} deg): '
                          'wrong corner')
            else:
                if now - self.last_log > 5.0:
                    self.get_logger().info(
                        f'marker {mid} at {dist:.1f} m: camera ({x:.2f}, {y:.2f}, '
                        f'{math.degrees(yaw):.0f} deg) agrees with AMCL (diff {err:.2f} m)')
                    self.last_log = now
                return
        if self.mode != 'tiebreak':
            if now - self.last_log > 2.0:
                self.get_logger().info(f'[monitor] marker {mid}: {reason} (no correction)')
                self.last_log = now
            return
        if now - self.last_pub < self.cooldown:
            return
        self.publish(self.init_pub, stamp, x, y, yaw, sigma, sigma_yaw)
        self.last_pub = now
        self.n_pub += 1
        self.history.clear()
        self.get_logger().info(
            f'/initialpose #{self.n_pub} from marker {mid} at {dist:.1f} m: ({x:.2f}, {y:.2f}, '
            f'{math.degrees(yaw):.0f} deg), sigma {sigma:.2f} m. Reason: {reason}')

    def publish(self, pub, stamp, x, y, yaw, sigma, sigma_yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = stamp
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = sigma ** 2
        cov[35] = sigma_yaw ** 2
        msg.pose.covariance = cov
        pub.publish(msg)


def main():
    rclpy.init()
    node = ArucoLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
