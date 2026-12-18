"""Nodo del progetto: localizzazione globale con AMCL, poi navigazione verso il goal.

Macchina a stati:
  1. ATTESA      aspetta che AMCL sia attivo
  2. INIT        chiama /reinitialize_global_localization: particelle su tutta la mappa
  3. LOCALIZZA   esplora con un percorso "a croce" (avanti/indietro su un asse,
                 rotazione di 90 gradi, avanti/indietro sul secondo asse)
                 per vedere la stanza da punti di vista diversi, finche' almeno il 75%
                 delle particelle e' raccolto attorno alla stima E il robot ha percorso
                 almeno min_travel metri (evita di fidarsi di una sola vista ambigua)
  4. NAVIGA      invia il goal a Nav2 (percorso piu' breve, evitando ostacoli)
  5. ARRIVO      stampa l'esito

Il goal si passa come parametro (goal_x, goal_y, goal_yaw in metri/gradi);
se non e' dato, si sceglie in RViz con lo strumento "Publish Point".
"""
import math
import time

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.msg import ParticleCloud
from nav_msgs.msg import Odometry
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty


class GlobalLocalizer(Node):

    def __init__(self):
        super().__init__('global_localizer')
        # Parametri (modificabili con --ros-args -p nome:=valore)
        self.declare_parameter('goal_x', float('nan'))
        self.declare_parameter('goal_y', float('nan'))
        self.declare_parameter('goal_yaw', 0.0)            # gradi
        # Criterio di convergenza: frazione (pesata) di particelle vicine alla stima
        self.declare_parameter('cluster_radius', 0.25)     # m
        self.declare_parameter('cluster_yaw_deg', 15.0)    # gradi
        self.declare_parameter('min_fraction', 0.75)       # 75% delle particelle
        self.declare_parameter('stable_checks', 3)         # controlli consecutivi richiesti
        # Esplorazione a croce
        self.declare_parameter('arm_length', 0.8)          # m: lunghezza di ogni braccio della croce
        self.declare_parameter('linear_speed', 0.18)       # m/s
        self.declare_parameter('rotate_speed', 0.6)        # rad/s (massima)
        self.declare_parameter('min_travel', 1.0)          # m percorsi prima di accettare la stima
        self.declare_parameter('safety_distance', 0.4)     # m: si ferma se un ostacolo e' piu' vicino
        self.declare_parameter('relocate_distance', 1.0)   # m: spostamento verso lo spazio aperto
        self.declare_parameter('timeout', 120.0)           # s massimi per localizzarsi

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        amcl_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_pose, amcl_qos)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(ParticleCloud, 'particle_cloud', self.on_particles,
                                 qos_profile_sensor_data)
        self.create_subscription(PointStamped, 'clicked_point', self.on_click, 10)
        self.global_loc = self.create_client(Empty, 'reinitialize_global_localization')

        self.pose = None
        self.pose_stamp = 0.0
        self.scan = None
        self.odom = None
        self.particles = None
        self.particles_stamp = 0.0
        self.clicked = None

    # ---------- callback ----------
    def on_pose(self, msg):
        self.pose = msg
        self.pose_stamp = time.time()

    def on_scan(self, msg):
        self.scan = msg

    def on_odom(self, msg):
        self.odom = msg

    def on_particles(self, msg):
        self.particles = msg
        self.particles_stamp = time.time()

    def on_click(self, msg):
        self.clicked = msg

    # ---------- utilita' ----------
    def wait(self, seconds):
        end = time.time() + seconds
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

    def drive(self, v, w):
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)

    def uncertainty(self):
        """Deviazioni standard (x, y, yaw) dalla covarianza di AMCL."""
        c = self.pose.pose.covariance
        return math.sqrt(max(c[0], 0)), math.sqrt(max(c[7], 0)), math.sqrt(max(c[35], 0))

    def concentration(self):
        """Frazione (pesata) di particelle entro cluster_radius e cluster_yaw dalla stima.

        La covarianza di AMCL e' calcolata su TUTTE le particelle, comprese quelle casuali
        iniettate dal meccanismo di recupero: resta alta anche quando il robot e' gia'
        localizzato. Questa misura guarda invece quanto e' compatto il gruppo principale.
        """
        if self.particles is None or not self.particles.particles:
            return 0.0
        r = self.get_parameter('cluster_radius').value
        max_dyaw = math.radians(self.get_parameter('cluster_yaw_deg').value)
        est = self.pose.pose.pose
        ex, ey, eyaw = est.position.x, est.position.y, self.yaw_of(est.orientation)
        near = total = 0.0
        for p in self.particles.particles:
            total += p.weight
            dx, dy = p.pose.position.x - ex, p.pose.position.y - ey
            dyaw = math.atan2(math.sin(self.yaw_of(p.pose.orientation) - eyaw),
                              math.cos(self.yaw_of(p.pose.orientation) - eyaw))
            if dx * dx + dy * dy <= r * r and abs(dyaw) <= max_dyaw:
                near += p.weight
        return near / total if total > 0 else 0.0

    def clear(self, direction=0.0, dist=0.6, half_angle=math.radians(30)):
        """True se nella direzione indicata (0 = avanti, pi = dietro) non ci sono
        ostacoli entro dist, in un cono di +-half_angle."""
        s = self.scan
        if s is None:
            return False
        for i, r in enumerate(s.ranges):
            a = s.angle_min + i * s.angle_increment - direction
            a = math.atan2(math.sin(a), math.cos(a))
            if abs(a) <= half_angle and s.range_min < r < dist:
                return False
        return True

    def odom_pose(self):
        p = self.odom.pose.pose
        return p.position.x, p.position.y, self.yaw_of(p.orientation)

    @staticmethod
    def yaw_of(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    # ---------- fasi ----------
    def init_global(self):
        self.get_logger().info('Attendo il servizio di AMCL...')
        self.global_loc.wait_for_service()
        self.wait(2.0)
        self.global_loc.call_async(Empty.Request())
        self.wait(1.0)
        self.get_logger().info('Particelle distribuite su tutta la mappa: posizione sconosciuta.')

    def cross_segments(self):
        """Percorso a croce. Il lidar vede a 360 gradi, quindi non serve girarsi verso
        ogni braccio: basta muoversi avanti e indietro lungo un asse, ruotare di 90 gradi
        e ripetere sul secondo asse. Gli obiettivi 'goto' sono posizioni lungo l'asse
        corrente, misurate dal centro della croce (+arm avanti, -arm dietro, 0 = centro).
        'turn_rel' ruota rispetto all'asse corrente (0 = resta cosi', fissa il centro qui)."""
        arm = self.get_parameter('arm_length').value
        return [('turn_rel', 0.0),
                ('goto', +arm), ('goto', -arm), ('goto', 0.0),        # primo asse
                ('turn_rel', math.pi / 2),
                ('goto', +arm), ('goto', -arm), ('goto', 0.0)]        # secondo asse

    def most_open_direction(self):
        """Angolo (rispetto al robot) della direzione con piu' spazio libero:
        per ogni raggio prende la distanza minima in un corridoio di +-15 gradi."""
        s = self.scan
        n = len(s.ranges)
        half = max(1, int(math.radians(15) / s.angle_increment))
        r = [x if s.range_min < x < s.range_max else s.range_max for x in s.ranges]
        best_i = max(range(n), key=lambda i: min(r[(i + k) % n] for k in range(-half, half + 1)))
        return s.angle_min + best_i * s.angle_increment

    def localize(self):
        min_fraction = self.get_parameter('min_fraction').value
        stable_needed = self.get_parameter('stable_checks').value
        v_max = self.get_parameter('linear_speed').value
        w_max = self.get_parameter('rotate_speed').value
        min_travel = self.get_parameter('min_travel').value
        safety = self.get_parameter('safety_distance').value
        timeout = self.get_parameter('timeout').value

        while self.odom is None and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

        start = time.time()
        stable = 0
        last_check = last_log = 0.0
        travelled = 0.0
        x_prev, y_prev, yaw0 = self.odom_pose()
        segs = self.cross_segments()
        seg_i = 0
        center, axis = (x_prev, y_prev), yaw0
        relocate = self.get_parameter('relocate_distance').value
        while rclpy.ok():
            elapsed = time.time() - start
            if elapsed > timeout:
                self.drive(0.0, 0.0)
                self.get_logger().error('Localizzazione fallita: timeout.')
                return False

            # --- movimento ---
            x, y, yaw = self.odom_pose()
            travelled += math.hypot(x - x_prev, y - y_prev)
            x_prev, y_prev = x, y
            if seg_i >= len(segs):
                # croce finita senza convergere: probabilmente il robot e' in una zona
                # poco informativa (es. una rientranza). Si sposta verso lo spazio piu'
                # aperto e rifa' la croce da li', per vedere la stanza da un punto nuovo.
                self.get_logger().info('Croce completata senza convergenza: '
                                       'mi sposto verso lo spazio piu\' aperto.')
                segs = [('face_open', None), ('goto', relocate)] + self.cross_segments()
                seg_i = 0
            kind, target = segs[seg_i]
            if kind == 'turn_rel':
                segs[seg_i] = ('turn', axis + target)
                continue
            if kind == 'face_open':
                segs[seg_i] = ('turn', yaw + self.most_open_direction())
                continue
            if kind == 'turn':
                err = math.atan2(math.sin(target - yaw), math.cos(target - yaw))
                if abs(err) < math.radians(3):
                    self.drive(0.0, 0.0)
                    center, axis = (x, y), target       # nuovo asse, centrato qui
                    seg_i += 1
                else:
                    self.drive(0.0, max(-w_max, min(w_max, 1.5 * err)))
            else:
                # posizione attuale lungo l'asse, rispetto al centro della croce
                pos = (x - center[0]) * math.cos(axis) + (y - center[1]) * math.sin(axis)
                err = target - pos
                direction = 0.0 if err > 0 else math.pi          # avanti o retromarcia
                if abs(err) < 0.03 or not self.clear(direction, safety):
                    self.drive(0.0, 0.0)
                    seg_i += 1
                else:
                    self.drive(math.copysign(v_max, err), 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)

            # --- controllo di convergenza, una volta al secondo ---
            # considera solo stime e particelle arrivate DOPO l'inizializzazione globale
            if self.pose is None or self.pose_stamp < start or self.particles_stamp < start:
                continue
            if elapsed - last_check < 1.0:
                continue
            last_check = elapsed
            frac = self.concentration()
            stable = stable + 1 if frac >= min_fraction else 0
            if elapsed - last_log > 2.0:
                last_log = elapsed
                sx, sy, syaw = self.uncertainty()
                self.get_logger().info(
                    f'[{elapsed:4.0f} s] particelle vicine alla stima: {100 * frac:3.0f}%  '
                    f'percorsi: {travelled:.1f} m  '
                    f'(dev. std x={sx:.2f} m, y={sy:.2f} m, yaw={math.degrees(syaw):.0f} deg)')
            if stable >= stable_needed and travelled >= min_travel:
                self.drive(0.0, 0.0)
                p = self.pose.pose.pose
                self.get_logger().info(
                    f'LOCALIZZATO in {elapsed:.1f} s ({travelled:.1f} m percorsi): '
                    f'x={p.position.x:.2f} m, y={p.position.y:.2f} m, '
                    f'yaw={math.degrees(self.yaw_of(p.orientation)):.0f} deg')
                return True
        return False

    def get_goal(self):
        gx = self.get_parameter('goal_x').value
        gy = self.get_parameter('goal_y').value
        gyaw = math.radians(self.get_parameter('goal_yaw').value)
        if math.isnan(gx) or math.isnan(gy):
            self.get_logger().info('Scegli il goal in RViz con "Publish Point" e clicca sulla mappa.')
            self.clicked = None
            while rclpy.ok() and self.clicked is None:
                rclpy.spin_once(self, timeout_sec=0.1)
            gx, gy = self.clicked.point.x, self.clicked.point.y
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.pose.position.x = gx
        goal.pose.position.y = gy
        goal.pose.orientation.z = math.sin(gyaw / 2)
        goal.pose.orientation.w = math.cos(gyaw / 2)
        return goal


def main():
    rclpy.init()
    node = GlobalLocalizer()
    nav = BasicNavigator()

    # 1. ATTESA: AMCL attivo (non usiamo setInitialPose: la posa e' sconosciuta)
    nav._waitForNodeToActivate('amcl')
    # 2-3. INIT + LOCALIZZA
    node.init_global()
    if not node.localize():
        rclpy.shutdown()
        return
    # Nav2 attivo (localizer='robot_localization' evita l'attesa della posa iniziale manuale)
    nav.waitUntilNav2Active(localizer='robot_localization')

    # 4. NAVIGA
    goal = node.get_goal()
    node.get_logger().info(
        f'Navigo verso x={goal.pose.position.x:.2f} m, y={goal.pose.position.y:.2f} m')
    t0 = time.time()
    nav.goToPose(goal)
    while not nav.isTaskComplete():
        fb = nav.getFeedback()
        if fb:
            node.get_logger().info(f'Distanza rimanente: {fb.distance_remaining:.2f} m',
                                   throttle_duration_sec=2.0)
        rclpy.spin_once(node, timeout_sec=0.1)

    # 5. ARRIVO
    result = nav.getResult()
    if result == TaskResult.SUCCEEDED:
        node.get_logger().info(f'GOAL RAGGIUNTO in {time.time() - t0:.1f} s')
    else:
        node.get_logger().error(f'Navigazione non riuscita: {result}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
