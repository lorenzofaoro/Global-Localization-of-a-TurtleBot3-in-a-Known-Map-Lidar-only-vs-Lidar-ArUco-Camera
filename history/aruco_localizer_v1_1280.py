"""Estensione camera: marker ArUco agli angoli per togliere l'ambiguita' tra gli angoli.

Il lidar vede in ogni angolo due pareti perpendicolari, uguali nei quattro angoli:
AMCL puo' convergere nell'angolo sbagliato. Qui ogni angolo ha un marker ArUco con
un ID diverso (config/aruco_markers.yaml), quindi basta vederne uno per sapere
"in quale angolo sono". Gli ostacoli interni restano visibili solo dal lidar.

Il nodo, a ogni immagine:
  1. rileva i marker con cv2.aruco;
  2. stima la posa del marker rispetto alla camera (solvePnP, metodo IPPE_SQUARE) e
     inverte la catena di trasformazioni per avere la posa del robot nella mappa:
        T_map_base = T_map_marker * inv(T_cam_marker) * inv(T_base_cam)
     (T_base_cam arriva dal TF statico pubblicato da robot_state_publisher);
  3. raffina la posa con il vincolo "robot sul pavimento": solo (x, y, yaw), minimizzando
     l'errore di riproiezione dei 4 angoli (Levenberg-Marquardt). Da lontano solvePnP
     da solo sbaglia anche di metri, con il vincolo l'errore resta sotto 1 m a 6 m;
  4. scarta le stime con errore di riproiezione alto o marker troppo lontano
     e accetta una stima solo se N immagini di fila danno la stessa posa;
  5. decide se correggere AMCL pubblicando /initialpose (modalita' 'tiebreak'):
       - AMCL non ancora convergente (covarianza grande)  -> parte dalla posa camera;
       - AMCL convergente ma lontano dalla posa camera     -> angolo sbagliato, correzione;
       - AMCL convergente e d'accordo                      -> non fa nulla, la precisione
                                                              resta al lidar.
In modalita' 'monitor' non pubblica mai /initialpose: stampa solo il confronto
(utile per il confronto "solo lidar" contro "lidar + camera" nel report).
Le stime accettate escono sempre su /aruco/pose (visibile in RViz).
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


# ---------------------------------------------------------------- funzioni di geometria
def transform(R, t):
    """Matrice omogenea 4x4 da rotazione 3x3 e traslazione."""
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


# Assi del sistema "marker" di OpenCV espressi nel sistema del pannello in Gazebo
# (pannello: x = normale verso la stanza, y = destra di chi guarda, z = su).
# OpenCV: x_marker = destra, y_marker = su, z_marker = uscente dal marker.
MARKER_IN_PANEL = np.array([[0.0, 0.0, 1.0],
                            [1.0, 0.0, 0.0],
                            [0.0, 1.0, 0.0]])


def marker_in_map(x, y, z, yaw):
    """T_map_marker per un marker con centro (x, y, z) e normale orientata come yaw."""
    return transform(rot_z(yaw) @ MARKER_IN_PANEL, (x, y, z))


def marker_corners_in_map(T_map_marker, marker_len):
    """Angoli del marker nella mappa, nell'ordine di cv2.aruco (in alto a sx, poi orario)."""
    h = marker_len / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])
    return obj, (T_map_marker[:3, :3] @ obj.T).T + T_map_marker[:3, 3]


def project(pose, pts_map, K, T_base_cam):
    """Proietta punti della mappa nell'immagine con il robot in pose = (x, y, yaw)."""
    T_map_cam = transform(rot_z(pose[2]), (pose[0], pose[1], 0.0)) @ T_base_cam
    T_cam_map = np.linalg.inv(T_map_cam)
    pc = (T_cam_map[:3, :3] @ pts_map.T).T + T_cam_map[:3, 3]
    uv = (K @ pc.T).T
    return uv[:, :2] / uv[:, 2:3], pc[:, 2]


def refine_planar(pose, img, pts_map, K, T_base_cam, iters=40):
    """Levenberg-Marquardt su (x, y, yaw): il robot sta sul pavimento, quindi 3 incognite
    invece delle 6 di solvePnP, con 8 equazioni (4 angoli x 2 coordinate).
    Restituisce (posa, errore di riproiezione RMS in pixel)."""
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
    """Posa (x, y, yaw) del robot da un marker visto, errore RMS [px] e distanza [m].

    1. solvePnP (IPPE_SQUARE) da' fino a 2 soluzioni in 6 gradi di liberta'.
       Si aggiungono 5 pose di partenza ricavate da distanza apparente e direzione.
       Da lontano sono imprecise: il marker e' piccolo e la sua inclinazione si
       stima male (a 5 m anche 1 m di errore).
    2. Ogni posa di partenza, proiettata sul piano (x, y, yaw), fa da punto di partenza per
       refine_planar, che usa il vincolo "robot sul pavimento" e l'altezza nota di
       camera e marker. Si tiene la soluzione con l'errore di riproiezione minore."""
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
    # Altri punti di partenza, indipendenti da solvePnP: robot alla distanza stimata
    # dalla dimensione apparente del marker, su direzioni a -45..45 deg dalla normale.
    side = np.mean([np.linalg.norm(img[i] - img[(i + 1) % 4]) for i in range(4)])
    d0 = K[0, 0] * marker_len / max(side, 1.0)
    bearing = math.atan2(K[0, 2] - img[:, 0].mean(), K[0, 0])  # marker a sx = bearing > 0
    mx, my = T_map_marker[0, 3], T_map_marker[1, 3]
    normal = math.atan2(T_map_marker[1, 2], T_map_marker[0, 2])  # asse z del marker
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
    """cv2.aruco cambia API dalla 4.7: Ubuntu 24.04 ha la 4.6 (API vecchia)."""
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    new_api = hasattr(cv2.aruco, 'ArucoDetector')
    params = cv2.aruco.DetectorParameters() if new_api else cv2.aruco.DetectorParameters_create()
    # Finestre della soglia adattiva da 3 a 23 px a passi di 4 (default: 3, 13, 23).
    # Le finestre piccole servono per i marker lontani (5-6 m), che occupano ~30 px
    # con un bordo bianco di soli 5 px: con le finestre di default non li trova.
    params.adaptiveThreshWinSizeMin = 3
    params.adaptiveThreshWinSizeMax = 23
    params.adaptiveThreshWinSizeStep = 4
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX  # angoli sub-pixel
    if new_api:
        detector = cv2.aruco.ArucoDetector(dictionary, params)
        return lambda gray: detector.detectMarkers(gray)[:2]
    return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)[:2]


def image_to_gray(msg):
    """sensor_msgs/Image -> immagine in scala di grigi (senza cv_bridge)."""
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    if msg.encoding in ('rgb8', 'bgr8'):
        img = buf[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        code = cv2.COLOR_RGB2GRAY if msg.encoding == 'rgb8' else cv2.COLOR_BGR2GRAY
        return cv2.cvtColor(img, code)
    if msg.encoding == 'mono8':
        return buf[:, :msg.width].copy()
    raise ValueError(f'encoding non gestito: {msg.encoding}')


# ---------------------------------------------------------------- nodo
class ArucoLocalizer(Node):
    def __init__(self):
        super().__init__('aruco_localizer')
        default_cfg = os.path.join(get_package_share_directory('robot_localizer'),
                                   'config', 'aruco_markers.yaml')
        self.declare_parameter('markers_file', default_cfg)
        self.declare_parameter('mode', 'tiebreak')           # 'tiebreak' oppure 'monitor'
        self.declare_parameter('camera_frame', 'camera_rgb_optical_frame')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('max_range', 6.0)             # [m] marker piu' lontani: scartati
        self.declare_parameter('min_side_px', 14.0)          # lato minimo del marker in pixel
        self.declare_parameter('max_rms', 1.5)               # [px] errore di riproiezione massimo
        self.declare_parameter('confirm', 3)                 # immagini di fila coerenti
        self.declare_parameter('converged_sigma', 0.5)       # [m] AMCL "convergente" sotto
        self.declare_parameter('disagree_dist', 1.5)         # [m] oltre: AMCL sbagliato
        self.declare_parameter('disagree_yaw_deg', 60.0)
        self.declare_parameter('cooldown', 3.0)              # [s] tra due /initialpose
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
            f'Marker caricati: {sorted(self.markers)} (lato {self.marker_len} m), modalita\' {self.mode}')

    # ---- callback
    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.D = np.array(msg.d if len(msg.d) else [0.0] * 5, dtype=np.float64)
            self.get_logger().info(f'Calibrazione camera: fx={self.K[0, 0]:.1f} '
                                   f'cx={self.K[0, 2]:.1f} cy={self.K[1, 2]:.1f}')

    def on_amcl(self, msg):
        q = msg.pose.pose.orientation
        c = msg.pose.covariance
        self.amcl = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                     math.sqrt(max(c[0], 0.0) + max(c[7], 0.0)))

    def base_to_camera(self):
        """T_base_cam dal TF statico (letto una volta sola)."""
        if self.T_base_cam is None:
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, self.camera_frame, Time())
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'TF {self.base_frame}->{self.camera_frame} non pronto: {e}',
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
        best = None
        if ids is not None:
            for c, mid in zip(corners, ids.ravel()):
                mid = int(mid)
                if mid not in self.markers:
                    continue
                pts = c.reshape(4, 2)
                side = min(np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4))
                if side < self.min_side:
                    continue
                (x, y, yaw), rms, dist = estimate_robot_pose(
                    pts, self.marker_len, self.K, self.D, self.markers[mid], self.T_base_cam)
                if rms > self.max_rms or dist > self.max_range:
                    continue
                if best is None or dist < best[1][3]:   # marker piu' vicino = piu' preciso
                    best = (mid, (x, y, yaw, dist))
        if best is None:
            self.history.clear()
            return
        mid, (x, y, yaw, dist) = best
        self.history.append((x, y, yaw, dist))
        if len(self.history) < self.confirm or not self.consistent():
            return
        self.decide(msg.header.stamp, mid, x, y, yaw, dist)

    def consistent(self):
        """Le ultime N stime devono coincidere (il robot puo' ruotare: tolleranza su yaw)."""
        x0, y0, yaw0, d0 = self.history[-1]
        tol = 0.1 + 0.06 * d0
        return all(math.hypot(x - x0, y - y0) < tol and abs(angle_diff(yaw, yaw0)) < math.radians(20)
                   for x, y, yaw, _ in self.history)

    # ---- decisione
    def decide(self, stamp, mid, x, y, yaw, dist):
        sigma = 0.05 + 0.06 * dist         # la stima peggiora con la distanza (test offline)
        sigma_yaw = math.radians(8) + 0.02 * dist
        self.publish(self.pose_pub, stamp, x, y, yaw, sigma, sigma_yaw)

        now = time.monotonic()
        if self.amcl is None or self.amcl[3] > self.conv_sigma:
            reason = 'AMCL non ancora convergente'
        else:
            ax, ay, ayaw, asig = self.amcl
            err = math.hypot(ax - x, ay - y)
            eyaw = abs(angle_diff(ayaw, yaw))
            if err > max(self.dis_dist, 3 * sigma) or eyaw > self.dis_yaw:
                reason = (f'AMCL in disaccordo ({err:.2f} m, {math.degrees(eyaw):.0f} deg): '
                          'angolo sbagliato')
            else:
                if now - self.last_log > 5.0:
                    self.get_logger().info(
                        f'marker {mid} a {dist:.1f} m: camera ({x:.2f}, {y:.2f}, '
                        f'{math.degrees(yaw):.0f} deg) d\'accordo con AMCL (diff {err:.2f} m)')
                    self.last_log = now
                return
        if self.mode != 'tiebreak':
            if now - self.last_log > 2.0:
                self.get_logger().info(f'[monitor] marker {mid}: {reason} (nessuna correzione)')
                self.last_log = now
            return
        if now - self.last_pub < self.cooldown:
            return
        self.publish(self.init_pub, stamp, x, y, yaw, sigma, sigma_yaw)
        self.last_pub = now
        self.n_pub += 1
        self.history.clear()
        self.get_logger().info(
            f'/initialpose #{self.n_pub} da marker {mid} a {dist:.1f} m: ({x:.2f}, {y:.2f}, '
            f'{math.degrees(yaw):.0f} deg), sigma {sigma:.2f} m. Motivo: {reason}')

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
