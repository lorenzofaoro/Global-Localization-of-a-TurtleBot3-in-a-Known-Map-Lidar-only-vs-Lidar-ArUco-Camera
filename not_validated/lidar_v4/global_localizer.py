"""Nodo del progetto: localizzazione globale con AMCL, poi navigazione verso il goal.

Macchina a stati:
  1. ATTESA      aspetta che AMCL sia attivo
  2. INIT        chiama /reinitialize_global_localization: particelle su tutta la mappa
  3. LOCALIZZA   esplora a tratti verso lo spazio piu' aperto (da un angolo = verso
                 il centro, da dove il lidar vede tutta la stanza), finche' almeno il 75%
                 delle particelle e' raccolto attorno alla stima E il robot ha percorso
                 almeno min_travel metri (evita di fidarsi di una sola vista ambigua)
  4. NAVIGA      invia il goal a Nav2 (percorso piu' breve, evitando ostacoli)
  5. ARRIVO      stampa l'esito

Il goal si passa come parametro (goal_x, goal_y, goal_yaw in metri/gradi);
se non e' dato, si sceglie in RViz con lo strumento "Publish Point".
"""
import math
import os
import time

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.msg import ParticleCloud
from nav_msgs.msg import Odometry
from ament_index_python.packages import get_package_share_directory
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty

from robot_localizer.map_utils import load_map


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
        # Esplorazione verso lo spazio aperto
        self.declare_parameter('leg_length', 1.5)          # m: lunghezza massima di ogni tratto
        self.declare_parameter('linear_speed', 0.22)       # m/s (max Waffle 0.26)
        self.declare_parameter('rotate_speed', 0.6)        # rad/s (massima)
        self.declare_parameter('min_travel', 1.0)          # m percorsi prima di accettare la stima
        self.declare_parameter('safety_distance', 0.35)    # m: si ferma se un ostacolo e' piu' vicino
        self.declare_parameter('robot_half_width', 0.2)    # m: meta' larghezza del Waffle + margine
        self.declare_parameter('timeout', 120.0)           # s massimi per localizzarsi
        # Verifica dopo la convergenza
        self.declare_parameter('refine_updates', 5)        # aggiornamenti AMCL da fermo
        self.declare_parameter('match_tolerance', 0.15)    # m: raggio 'coerente con la mappa'
        self.declare_parameter('min_match', 0.50)          # frazione minima di raggi coerenti
        self.declare_parameter('laser_x_offset', -0.064)   # m: posizione del lidar sul Waffle
        self.declare_parameter('map_yaml', os.path.join(
            get_package_share_directory('robot_localizer'), 'maps', 'room.yaml'))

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
        self.nomotion = self.create_client(Empty, 'request_nomotion_update')
        self.load_occupancy()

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

    # ---------- verifica della stima ----------
    def load_occupancy(self):
        """Legge la mappa e prepara la griglia delle celle occupate (usata da match_score)."""
        meta, w, h, px = load_map(self.get_parameter('map_yaml').value)
        occ_limit = int(255 * (1 - meta['occupied_thresh']))   # PGM: scuro = occupato
        occ = bytes(1 if v < occ_limit else 0 for v in px)
        self.grid = (occ, w, h, meta['resolution'], meta['origin'][0], meta['origin'][1])

    def expected_range(self, x0, y0, a, max_range):
        """Distanza a cui un raggio partito da (x0, y0) con angolo a incontra un
        ostacolo della mappa (ray casting a passi di mezza cella)."""
        occ, w, h, res, ox, oy = self.grid
        step = res / 2
        c, s = math.cos(a), math.sin(a)
        d = 0.0
        while d < max_range:
            col = int((x0 + d * c - ox) / res)
            row = h - 1 - int((y0 + d * s - oy) / res)
            if not (0 <= row < h and 0 <= col < w) or occ[row * w + col]:
                return d
            d += step
        return float('inf')

    def match_score(self):
        """Frazione dei raggi del lidar che misurano la distanza prevista dalla mappa
        nella posa stimata da AMCL (entro match_tolerance; oltre la portata conta come
        'nessun ostacolo' in entrambi i casi).

        Non basta controllare che i punti cadano vicino a un ostacolo: un punto che
        finisce dentro un ostacolo pieno sembrerebbe giusto (vedi il cilindro scambiato
        per il box). Tracciando i raggi sulla mappa si scoprono anche i raggi che
        'attraversano' un ostacolo o si fermano dove la mappa e' vuota."""
        p = self.pose.pose.pose
        x, y, yaw = p.position.x, p.position.y, self.yaw_of(p.orientation)
        lx = self.get_parameter('laser_x_offset').value
        tol = self.get_parameter('match_tolerance').value
        x0, y0 = x + lx * math.cos(yaw), y + lx * math.sin(yaw)
        s = self.scan
        hit = total = 0
        for i in range(0, len(s.ranges), 2):           # un raggio ogni due basta
            r = s.ranges[i]
            if math.isnan(r) or r < s.range_min:
                continue
            measured = r if r < s.range_max else float('inf')
            expected = self.expected_range(x0, y0, yaw + s.angle_min + i * s.angle_increment,
                                           s.range_max)
            total += 1
            if math.isinf(measured) and math.isinf(expected):
                hit += 1
            elif abs(measured - expected) < tol:
                hit += 1
        return hit / total if total else 0.0

    def refine(self):
        """Affinamento da fermo. AMCL aggiorna la stima solo dopo 0,1 m o 0,1 rad di
        movimento, quindi quando il robot si ferma la stima e' 'vecchia' di qualche
        centimetro nella direzione di marcia. Il servizio request_nomotion_update
        forza un aggiornamento con il robot fermo: se ne chiedono alcuni di fila."""
        self.drive(0.0, 0.0)
        self.wait(0.5)
        if not self.nomotion.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('Servizio request_nomotion_update non disponibile.')
            return
        for _ in range(self.get_parameter('refine_updates').value):
            self.nomotion.call_async(Empty.Request())
            self.wait(0.4)

    # ---------- fasi ----------
    def init_global(self):
        self.get_logger().info('Attendo il servizio di AMCL...')
        self.global_loc.wait_for_service()
        self.wait(2.0)
        self.global_loc.call_async(Empty.Request())
        self.wait(1.0)
        self.get_logger().info('Particelle distribuite su tutta la mappa: posizione sconosciuta.')

    def free_along(self, direction):
        """Spazio libero [m] davanti al robot se si muovesse nella direzione indicata
        (angolo rispetto al robot). Considera un corridoio largo quanto il robot:
        per ogni punto del lidar calcola la distanza lungo la direzione e lo
        scostamento laterale; contano solo i punti che cadrebbero nel corridoio."""
        s = self.scan
        half_w = self.get_parameter('robot_half_width').value
        free = s.range_max
        for i, r in enumerate(s.ranges):
            if not (s.range_min < r < s.range_max):
                continue
            d = s.angle_min + i * s.angle_increment - direction
            along, lateral = r * math.cos(d), r * math.sin(d)
            if along > 0.0 and abs(lateral) < half_w:
                free = min(free, along)
        return free

    def open_direction(self, avoid=(), step_deg=5):
        """Direzione (rispetto al robot) con piu' spazio libero nel corridoio del robot.

        'avoid' e' una lista di (angolo rispetto al robot, peso): le direzioni entro
        +-40 gradi da quegli angoli hanno il punteggio moltiplicato per il peso.
        Serve a non tornare da dove si arriva e a non riprovare direzioni bloccate.
        Restituisce (angolo, spazio libero)."""
        best_a, best_score, best_free = 0.0, -1.0, 0.0
        for k in range(0, 360, step_deg):
            a = math.radians(k - 180)
            free = self.free_along(a)
            score = free
            for av, weight in avoid:
                if abs(math.atan2(math.sin(a - av), math.cos(a - av))) < math.radians(40):
                    score *= weight
            if score > best_score:
                best_a, best_score, best_free = a, score, free
        return best_a, best_free

    def localize(self):
        """Esplorazione verso lo spazio aperto.

        Da un angolo il lidar (portata 3,5 m) vede quasi solo due pareti ad angolo
        retto, uguali nei quattro angoli. Ruotare non aiuta (il lidar vede gia' a 360
        gradi): serve spostarsi dove la vista e' unica. Il robot quindi fa dei 'tratti':
        si gira verso la direzione piu' libera (da un angolo = verso il centro) e avanza
        fino a leg_length metri o finche' trova un ostacolo; poi sceglie un nuovo tratto,
        evitando di tornare da dove e' venuto. Si ferma appena AMCL converge.

        Anti-blocco: se un tratto finisce quasi senza movimento, quella direzione viene
        segnata come bloccata e penalizzata; dopo 3 tratti bloccati di fila il robot
        fa una breve retromarcia (se dietro e' libero) per uscire da spazi stretti."""
        min_fraction = self.get_parameter('min_fraction').value
        stable_needed = self.get_parameter('stable_checks').value
        v_max = self.get_parameter('linear_speed').value
        w_max = self.get_parameter('rotate_speed').value
        min_travel = self.get_parameter('min_travel').value
        safety = self.get_parameter('safety_distance').value
        leg_length = self.get_parameter('leg_length').value
        timeout = self.get_parameter('timeout').value
        min_match = self.get_parameter('min_match').value

        while (self.odom is None or self.scan is None) and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

        start = since = time.time()     # since: ultima inizializzazione globale
        stable = rejected = 0
        last_check = last_log = 0.0
        travelled = 0.0
        x_prev, y_prev, _ = self.odom_pose()
        state = 'choose'            # choose -> turn -> forward -> choose ... (backup se bloccato)
        heading = 0.0               # direzione del tratto (frame odom)
        leg_start = (x_prev, y_prev)
        came_from = None            # direzione da cui si arriva (frame odom)
        blocked = []                # direzioni bloccate (frame odom)
        stuck = 0                   # tratti bloccati di fila
        legs = 0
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
            if state == 'choose':
                avoid = [(b - yaw, 0.1) for b in blocked]
                if came_from is not None:
                    avoid.append((came_from - yaw, 0.3))
                rel, free = self.open_direction(avoid)
                heading = yaw + rel
                legs += 1
                self.get_logger().info(
                    f'Tratto {legs}: verso {math.degrees(rel):+.0f} deg '
                    f'(spazio libero {free:.1f} m)')
                state = 'turn'
            elif state == 'turn':
                err = math.atan2(math.sin(heading - yaw), math.cos(heading - yaw))
                if abs(err) < math.radians(4):
                    self.drive(0.0, 0.0)
                    leg_start = (x, y)
                    state = 'forward'
                else:
                    self.drive(0.0, max(-w_max, min(w_max, 1.5 * err)))
            elif state == 'forward':
                done = math.hypot(x - leg_start[0], y - leg_start[1])
                if done >= leg_length or self.free_along(0.0) < safety:
                    self.drive(0.0, 0.0)
                    if done < 0.1:
                        # tratto bloccato: non riprovare questa direzione
                        blocked = (blocked + [heading])[-6:]
                        stuck += 1
                        self.get_logger().warn(f'Tratto {legs} bloccato ({stuck} di fila).')
                    else:
                        blocked, stuck = [], 0
                        came_from = heading + math.pi
                    if stuck >= 3:
                        self.get_logger().warn('Spazio stretto: breve retromarcia.')
                        leg_start = (x, y)
                        stuck = 0
                        state = 'backup'
                    else:
                        state = 'choose'
                else:
                    # piccola correzione per restare sulla direzione del tratto
                    err = math.atan2(math.sin(heading - yaw), math.cos(heading - yaw))
                    self.drive(v_max, max(-0.5, min(0.5, 1.0 * err)))
            else:  # backup: retromarcia di 0.25 m se dietro e' libero
                done = math.hypot(x - leg_start[0], y - leg_start[1])
                if done >= 0.25 or self.free_along(math.pi) < 0.25:
                    self.drive(0.0, 0.0)
                    blocked = []
                    state = 'choose'
                else:
                    self.drive(-0.1, 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)

            # --- controllo di convergenza, una volta al secondo ---
            # considera solo stime e particelle arrivate DOPO l'inizializzazione globale
            if self.pose is None or self.pose_stamp < since or self.particles_stamp < since:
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
                self.refine()
                score = self.match_score()
                p = self.pose.pose.pose
                if score < min_match:
                    # falsa convergenza: AMCL e' sicuro ma il lidar non coincide con la
                    # mappa nella posa stimata. Si ridistribuiscono le particelle e si
                    # continua a esplorare.
                    self.get_logger().warn(
                        f'Stima scartata: solo {100 * score:.0f}% dei punti laser coincide '
                        f'con la mappa (x={p.position.x:.2f}, y={p.position.y:.2f}). '
                        f'Ricomincio la localizzazione globale.')
                    self.global_loc.call_async(Empty.Request())
                    self.wait(1.0)
                    since = time.time()
                    stable = 0
                    rejected += 1
                    state = 'choose'
                    continue
                self.get_logger().info(
                    f'LOCALIZZATO in {time.time() - start:.1f} s ({travelled:.1f} m percorsi): '
                    f'x={p.position.x:.2f} m, y={p.position.y:.2f} m, '
                    f'yaw={math.degrees(self.yaw_of(p.orientation)):.0f} deg  '
                    f'(punti laser sulla mappa: {100 * score:.0f}%, stime scartate: {rejected})')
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

    # Durante l'esplorazione la posa era sbagliata: il laser puo' aver segnato ostacoli
    # fantasma nelle costmap di Nav2. Si cancellano prima di navigare.
    nav.clearAllCostmaps()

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
