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
  4-5. NAVIGA + ARRIVO  come global_localizer.

Il file global_localizer.py non viene modificato: questa classe lo estende.
Uso (con aruco_spawn.launch.py avviato):
  ros2 run robot_localizer camera_localizer
"""
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped

import robot_localizer.global_localizer as gl


class CameraLocalizer(gl.GlobalLocalizer):

    def __init__(self):
        super().__init__()
        self.declare_parameter('look_speed', 0.3)      # rad/s: ~17 gradi/s, giro in ~21 s
        self.camera_fix = None                         # (istante, x, y) dell'ultima /initialpose
        self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self.on_camera_fix, 10)

    def on_camera_fix(self, msg):
        p = msg.pose.pose.position
        self.camera_fix = (time.time(), p.x, p.y)
        self.get_logger().info(f'La camera ha visto un marker: posa iniziale ({p.x:.2f}, {p.y:.2f})')

    def look_around(self):
        """Giro sul posto. True se localizzato durante il giro."""
        w = self.get_parameter('look_speed').value
        min_fraction = self.get_parameter('min_fraction').value
        stable_needed = self.get_parameter('stable_checks').value
        while (self.odom is None or self.scan is None) and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().info(f'Giro di ricognizione a {math.degrees(w):.0f} deg/s per cercare un marker')
        start = time.time()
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
            if self.camera_fix is None or elapsed - last_check < 1.0:
                continue
            last_check = elapsed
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

    def localize(self):
        if self.look_around():
            return True
        if self.camera_fix is None:
            self.get_logger().warn('Nessun marker confermato nel giro: esploro con il lidar.')
        else:
            self.get_logger().warn('Marker visto ma particelle non ancora raccolte: continuo esplorando.')
        return super().localize()


def main():
    # Il main di global_localizer crea il nodo con il nome GlobalLocalizer del suo modulo:
    # lo sostituiamo con questa classe e riusiamo tutto il resto (Nav2, goal, arrivo).
    gl.GlobalLocalizer = CameraLocalizer
    gl.main()


if __name__ == '__main__':
    main()
