"""Localizzazione globale con camera + lidar (estensione ArUco).

E' global_localizer con una fase in piu' all'inizio, il "giro di ricognizione":

  1. ATTESA + INIT   come global_localizer (particelle su tutta la mappa)
  2. GIRO            il robot ruota sul posto, lentamente, per al massimo un giro
                     completo. Il lidar vede gia' a 360 gradi, ma la camera vede solo
                     ~60 gradi davanti: ruotando inquadra prima o poi un marker d'angolo.
                     La rotazione e' lenta perche' la camera arriva a ~2 immagini/s e
                     aruco_localizer vuole 2 immagini di fila con lo stesso marker.
                     Quando aruco_localizer pubblica /initialpose, le particelle si
                     concentrano attorno alla posa della camera; il robot continua a
                     ruotare (cosi' AMCL continua ad aggiornarsi con il lidar) finche'
                     le particelle sono raccolte come in global_localizer.
  3. ESPLORAZIONE    solo se il giro finisce senza localizzazione (nessun marker visibile,
                     per esempio coperto da un ostacolo): si passa all'esplorazione a
                     tratti di global_localizer, senza reinizializzare AMCL. Durante
                     i tratti aruco_localizer continua a correggere se vede un marker.
                     Alla fine c'e' un GIRO DI VERIFICA: la stima del solo lidar vale solo se
                     la camera la conferma (o se nemmeno da li' si vede un marker).
  4. AFFINAMENTO      da fermo, qualche aggiornamento di AMCL (request_nomotion_update)
                     per togliere il ritardo della stima accumulato durante il movimento.
  5-6. NAVIGA + ARRIVO  come global_localizer.

Il file global_localizer.py non viene modificato: questa classe lo estende.
Uso (con aruco_spawn.launch.py avviato):
  ros2 run robot_localizer camera_localizer
"""
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_srvs.srv import Empty

import robot_localizer.global_localizer as gl


class CameraLocalizer(gl.GlobalLocalizer):

    def __init__(self):
        super().__init__()
        self.declare_parameter('look_speed', 0.3)      # rad/s: ~17 gradi/s, giro in ~21 s
        self.declare_parameter('refine_updates', 5)    # aggiornamenti AMCL da fermo alla fine
        self.camera_fix = None                         # (istante, x, y) dell'ultima /initialpose
        self.reinit_time = 0.0                         # istante della reinizializzazione globale
        self.nomotion = self.create_client(Empty, 'request_nomotion_update')
        self.aruco_pose = None                         # (istante, x, y, yaw) da /aruco/pose
        self.look_start = 0.0
        self.create_subscription(PoseWithCovarianceStamped, 'aruco/pose', self.on_aruco_pose, 10)
        self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self.on_camera_fix, 10)

    def init_global(self):
        """Come in global_localizer, ma salva l'istante della reinizializzazione: una posa
        della camera arrivata PRIMA non vale (le particelle sono state sparse dopo).
        Succedeva nelle prove ripetute: dopo il teletrasporto la camera correggeva AMCL,
        poi la reinizializzazione cancellava la correzione."""
        self.get_logger().info('Attendo il servizio di AMCL...')
        self.global_loc.wait_for_service()
        self.wait(2.0)
        self.reinit_time = time.time()
        self.global_loc.call_async(Empty.Request())
        self.wait(1.0)
        self.get_logger().info('Particelle distribuite su tutta la mappa: posizione sconosciuta.')

    def fix_valid(self):
        return self.camera_fix is not None and self.camera_fix[0] > self.reinit_time

    def on_aruco_pose(self, msg):
        p = msg.pose.pose
        self.aruco_pose = (time.time(), p.position.x, p.position.y, self.yaw_of(p.orientation))

    def camera_agrees(self, since):
        """True se dopo 'since' la camera ha dato una posa vicina alla stima di AMCL."""
        if self.aruco_pose is None or self.aruco_pose[0] < since or self.pose is None:
            return False
        _, cx, cy, cyaw = self.aruco_pose
        p = self.pose.pose.pose
        dyaw = math.atan2(math.sin(cyaw - self.yaw_of(p.orientation)),
                          math.cos(cyaw - self.yaw_of(p.orientation)))
        # tolleranza larga sullo yaw: l'immagine e' di qualche decimo di secondo prima
        # e intanto il robot ruota
        return math.hypot(cx - p.position.x, cy - p.position.y) < 1.0 and abs(dyaw) < math.radians(45)

    def on_camera_fix(self, msg):
        p = msg.pose.pose.position
        self.camera_fix = (time.time(), p.x, p.y)
        self.get_logger().info(f'La camera ha visto un marker: posa iniziale ({p.x:.2f}, {p.y:.2f})')

    def look_around(self, verify=False):
        """Giro sul posto. True se localizzato durante il giro.

        verify=True: giro di VERIFICA dopo una localizzazione del solo lidar. Termina con
        successo se la camera vede un marker e conferma la stima di AMCL; se invece la
        camera la smentisce, aruco_localizer pubblica /initialpose e si aspetta che il
        lidar raccolga le particelle attorno alla nuova posa, come nel primo giro."""
        w = self.get_parameter('look_speed').value
        min_fraction = self.get_parameter('min_fraction').value
        stable_needed = self.get_parameter('stable_checks').value
        while (self.odom is None or self.scan is None) and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

        if verify:
            self.get_logger().info('Giro di verifica: cerco un marker per controllare la stima del lidar')
        else:
            self.get_logger().info(f'Giro di ricognizione a {math.degrees(w):.0f} deg/s per cercare un marker')
        start = time.time()
        self.look_start = start
        since = start if verify else self.reinit_time   # pose della camera valide da qui
        _, _, yaw_prev = self.odom_pose()
        turned = 0.0
        stable = 0
        last_check = last_log = 0.0
        while rclpy.ok():
            if turned >= 2 * math.pi:
                self.drive(0.0, 0.0)
                return False
            self.drive(0.0, w)
            rclpy.spin_once(self, timeout_sec=0.05)
            _, _, yaw = self.odom_pose()
            turned += abs(math.atan2(math.sin(yaw - yaw_prev), math.cos(yaw - yaw_prev)))
            yaw_prev = yaw

            elapsed = time.time() - start
            if elapsed - last_check < 1.0:
                continue
            last_check = elapsed
            fix_ok = self.camera_fix is not None and self.camera_fix[0] > since
            if verify and not fix_ok and self.camera_agrees(start):
                self.drive(0.0, 0.0)
                self.get_logger().info(
                    f'Stima del lidar CONFERMATA dalla camera (verifica di {elapsed:.1f} s, '
                    f'giro di {math.degrees(turned):.0f} deg)')
                return True
            if not fix_ok:
                continue
            # contano solo stime e particelle arrivate DOPO la posa della camera
            fix_t = self.camera_fix[0]
            if self.pose is None or self.pose_stamp < fix_t or self.particles_stamp < fix_t:
                continue
            frac = self.concentration()
            stable = stable + 1 if frac >= min_fraction else 0
            if elapsed - last_log > 2.0:
                last_log = elapsed
                self.get_logger().info(
                    f'[{elapsed:4.0f} s] giro {math.degrees(turned):3.0f} deg, '
                    f'particelle vicine alla stima: {100 * frac:3.0f}%')
            if stable >= stable_needed:
                self.drive(0.0, 0.0)
                p = self.pose.pose.pose
                self.get_logger().info(
                    f'LOCALIZZATO in {elapsed:.1f} s con camera + lidar (giro di '
                    f'{math.degrees(turned):.0f} deg, 0 m percorsi): x={p.position.x:.2f} m, '
                    f'y={p.position.y:.2f} m, yaw={math.degrees(self.yaw_of(p.orientation)):.0f} deg')
                return True
        return False

    def refine(self):
        """Affinamento da fermo. AMCL aggiorna la stima solo quando il robot si muove, e la
        stima arriva con un po' di ritardo: se il robot si ferma subito dopo la
        convergenza, la posa resta indietro (fino a ~7 gradi dopo il giro a 17 deg/s,
        ~20 cm dopo un tratto). Il servizio request_nomotion_update chiede ad AMCL di
        aggiornarsi con il prossimo scan anche da fermo: lo si chiama qualche volta."""
        self.drive(0.0, 0.0)
        self.wait(0.5)
        if not self.nomotion.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Servizio request_nomotion_update non disponibile: niente affinamento.')
            return
        for _ in range(self.get_parameter('refine_updates').value):
            self.nomotion.call_async(Empty.Request())
            self.wait(0.4)        # il lidar pubblica a 5 Hz: almeno uno scan nuovo
        p = self.pose.pose.pose
        self.get_logger().info(
            f'Posa affinata da fermo: x={p.position.x:.2f} m, y={p.position.y:.2f} m, '
            f'yaw={math.degrees(self.yaw_of(p.orientation)):.0f} deg')

    def localize(self):
        ok = self.look_around()
        if not ok:
            if not self.fix_valid():
                self.get_logger().warn('Nessun marker confermato nel giro: esploro con il lidar.')
            else:
                self.get_logger().warn('Marker visto ma particelle non ancora raccolte: continuo esplorando.')
            ok = super().localize()
            # Stima del solo lidar: puo' essere l'angolo sbagliato (prova 7 della seconda
            # serie con la camera: 5,4 m di errore). Dopo l'esplorazione il robot non e'
            # piu' nell'angolo di partenza, dove i marker erano troppo vicini o troppo
            # lontani: un secondo giro di solito ne inquadra uno.
            for _ in range(2):
                if not ok or self.look_around(verify=True):
                    break
                if self.camera_fix is not None and self.camera_fix[0] > self.look_start:
                    self.get_logger().warn('La camera ha corretto la stima: riprendo l\'esplorazione.')
                    ok = super().localize()
                else:
                    self.get_logger().warn('Nessun marker nel giro di verifica: tengo la stima del lidar.')
                    break
        if ok:
            self.refine()
        return ok


def main():
    # Il main di global_localizer crea il nodo con il nome GlobalLocalizer del suo modulo:
    # lo sostituiamo con questa classe e riusiamo tutto il resto (Nav2, goal, arrivo).
    gl.GlobalLocalizer = CameraLocalizer
    gl.main()


if __name__ == '__main__':
    main()
