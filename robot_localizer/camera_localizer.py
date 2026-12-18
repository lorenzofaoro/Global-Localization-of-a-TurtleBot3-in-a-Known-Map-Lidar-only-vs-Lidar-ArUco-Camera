"""Global localization with camera + lidar (ArUco extension).

It is global_localizer with one more phase at the beginning, the "reconnaissance turn":

  1. WAIT + INIT     as global_localizer (particles over the whole map)
  2. TURN            the robot rotates on the spot, slowly, for at most one full turn.
                     The lidar already sees 360 degrees, but the camera only sees
                     ~60 degrees ahead: by rotating, sooner or later it frames a corner
                     marker. The rotation is slow because the camera runs at ~2 images/s
                     and aruco_localizer wants 2 consecutive images of the same marker.
                     When aruco_localizer publishes /initialpose, the particles gather
                     around the camera pose; the robot keeps rotating (so AMCL keeps
                     updating with the lidar) until the particles are gathered as in
                     global_localizer.
  3. EXPLORATION     only if the turn ends without localization (no visible marker,
                     e.g. hidden by an obstacle): switch to the exploration legs of
                     global_localizer, without re-initializing AMCL. During the legs
                     aruco_localizer keeps correcting if it sees a marker.
  4-5. NAVIGATE + ARRIVE  as global_localizer.

The file global_localizer.py is not modified: this class extends it.
Usage (with aruco_spawn.launch.py running):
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
        self.declare_parameter('look_speed', 0.3)      # rad/s: ~17 degrees/s, one turn in ~21 s
        self.camera_fix = None                         # (time, x, y) of the last /initialpose
        self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self.on_camera_fix, 10)

    def init_global(self):
        # a camera pose received before the re-initialization is no longer valid
        # (needed in the repeated trials of run_trials_camera, where the robot is moved)
        self.camera_fix = None
        super().init_global()

    def on_camera_fix(self, msg):
        p = msg.pose.pose.position
        self.camera_fix = (time.time(), p.x, p.y)
        self.get_logger().info(f'The camera saw a marker: initial pose ({p.x:.2f}, {p.y:.2f})')

    def look_around(self):
        """Turn on the spot. True if localized during the turn."""
        w = self.get_parameter('look_speed').value
        min_fraction = self.get_parameter('min_fraction').value
        stable_needed = self.get_parameter('stable_checks').value
        while (self.odom is None or self.scan is None) and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().info(f'Reconnaissance turn at {math.degrees(w):.0f} deg/s to look for a marker')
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
            # only estimates and particles that arrived AFTER the camera pose count
            fix_t = self.camera_fix[0]
            if self.pose is None or self.pose_stamp < fix_t or self.particles_stamp < fix_t:
                continue
            frac = self.concentration()
            stable = stable + 1 if frac >= min_fraction else 0
            if elapsed - last_log > 2.0:
                last_log = elapsed
                self.get_logger().info(
                    f'[{elapsed:4.0f} s] turned {math.degrees(turned):3.0f} deg, '
                    f'particles close to the estimate: {100 * frac:3.0f}%')
            if stable >= stable_needed:
                self.drive(0.0, 0.0)
                p = self.pose.pose.pose
                self.get_logger().info(
                    f'LOCALIZED in {elapsed:.1f} s with camera + lidar (turn of '
                    f'{math.degrees(turned):.0f} deg, 0 m driven): x={p.position.x:.2f} m, '
                    f'y={p.position.y:.2f} m, yaw={math.degrees(self.yaw_of(p.orientation)):.0f} deg')
                return True
        return False

    def localize(self):
        if self.look_around():
            return True
        if self.camera_fix is None:
            self.get_logger().warn('No marker confirmed during the turn: exploring with the lidar.')
        else:
            self.get_logger().warn('Marker seen but particles not gathered yet: continuing with exploration.')
        return super().localize()


def main():
    # The main of global_localizer creates the node with the name GlobalLocalizer of its module:
    # replace it with this class and reuse everything else (Nav2, goal, arrival).
    gl.GlobalLocalizer = CameraLocalizer
    gl.main()


if __name__ == '__main__':
    main()
