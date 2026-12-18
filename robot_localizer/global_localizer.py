"""Project node: global localization with AMCL, then navigation to the goal.

State machine:
  1. WAIT        wait until AMCL is active
  2. INIT        call /reinitialize_global_localization: particles over the whole map
  3. LOCALIZE    explore in legs toward the most open space (from a corner = toward
                 the centre, where the lidar sees the whole room), until at least 75%
                 of the particles are gathered around the estimate AND the robot has
                 driven at least min_travel metres (do not trust a single ambiguous view)
  4. NAVIGATE    send the goal to Nav2 (shortest path, avoiding obstacles)
  5. ARRIVE      print the outcome

The goal is given as parameters (goal_x, goal_y, goal_yaw in metres/degrees);
if it is not given, it is picked in RViz with the "Publish Point" tool.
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
        # Parameters (change them with --ros-args -p name:=value)
        self.declare_parameter('goal_x', float('nan'))
        self.declare_parameter('goal_y', float('nan'))
        self.declare_parameter('goal_yaw', 0.0)            # degrees
        # Convergence test: (weighted) fraction of particles close to the estimate
        self.declare_parameter('cluster_radius', 0.25)     # m
        self.declare_parameter('cluster_yaw_deg', 15.0)    # degrees
        self.declare_parameter('min_fraction', 0.75)       # 75% of the particles
        self.declare_parameter('stable_checks', 3)         # consecutive checks required
        # Exploration toward the open space
        self.declare_parameter('leg_length', 1.5)          # m: maximum length of each leg
        self.declare_parameter('linear_speed', 0.22)       # m/s (Waffle max 0.26)
        self.declare_parameter('rotate_speed', 0.6)        # rad/s (maximum)
        self.declare_parameter('min_travel', 1.0)          # m driven before accepting the estimate
        self.declare_parameter('safety_distance', 0.35)    # m: stop if an obstacle is closer
        self.declare_parameter('robot_half_width', 0.2)    # m: half width of the Waffle + margin
        self.declare_parameter('timeout', 120.0)           # s: maximum time to localize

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

    # ---------- callbacks ----------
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

    # ---------- utilities ----------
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
        """Standard deviations (x, y, yaw) from the AMCL covariance."""
        c = self.pose.pose.covariance
        return math.sqrt(max(c[0], 0)), math.sqrt(max(c[7], 0)), math.sqrt(max(c[35], 0))

    def concentration(self):
        """(Weighted) fraction of particles within cluster_radius and cluster_yaw of the estimate.

        The AMCL covariance is computed over ALL the particles, including the random ones
        injected by the recovery mechanism: it stays high even when the robot is already
        localized. This measure looks instead at how compact the main cluster is.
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
        """True if there are no obstacles within dist in the given direction
        (0 = ahead, pi = behind), in a cone of +-half_angle."""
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

    # ---------- phases ----------
    def init_global(self):
        self.get_logger().info('Waiting for the AMCL service...')
        self.global_loc.wait_for_service()
        self.wait(2.0)
        self.global_loc.call_async(Empty.Request())
        self.wait(1.0)
        self.get_logger().info('Particles spread over the whole map: position unknown.')

    def free_along(self, direction):
        """Free space [m] ahead of the robot if it moved in the given direction
        (angle relative to the robot). Considers a corridor as wide as the robot:
        for each lidar point it computes the distance along the direction and the
        lateral offset; only the points that would fall inside the corridor count."""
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
        """Direction (relative to the robot) with the most free space in the robot corridor.

        'avoid' is a list of (angle relative to the robot, weight): directions within
        +-40 degrees of those angles have their score multiplied by the weight.
        Used not to go back where the robot came from and not to retry blocked directions.
        Returns (angle, free space)."""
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
        """Exploration toward the open space.

        From a corner the lidar (3.5 m range) sees almost only two walls at a right
        angle, identical in the four corners. Rotating does not help (the lidar already
        sees 360 degrees): the robot must move to where the view is unique. So it drives
        in 'legs': it turns toward the most open direction (from a corner = toward the
        centre) and drives up to leg_length metres or until it finds an obstacle; then it
        chooses a new leg, avoiding going back where it came from. It stops as soon as
        AMCL converges.

        Anti-blocking: if a leg ends with almost no motion, that direction is marked as
        blocked and penalised; after 3 blocked legs in a row the robot reverses briefly
        (if the space behind is free) to get out of tight spaces."""
        min_fraction = self.get_parameter('min_fraction').value
        stable_needed = self.get_parameter('stable_checks').value
        v_max = self.get_parameter('linear_speed').value
        w_max = self.get_parameter('rotate_speed').value
        min_travel = self.get_parameter('min_travel').value
        safety = self.get_parameter('safety_distance').value
        leg_length = self.get_parameter('leg_length').value
        timeout = self.get_parameter('timeout').value

        while (self.odom is None or self.scan is None) and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

        start = time.time()
        stable = 0
        last_check = last_log = 0.0
        travelled = 0.0
        x_prev, y_prev, _ = self.odom_pose()
        state = 'choose'            # choose -> turn -> forward -> choose ... (backup if stuck)
        heading = 0.0               # direction of the leg (odom frame)
        leg_start = (x_prev, y_prev)
        came_from = None            # direction the robot came from (odom frame)
        blocked = []                # blocked directions (odom frame)
        stuck = 0                   # blocked legs in a row
        legs = 0
        while rclpy.ok():
            elapsed = time.time() - start
            if elapsed > timeout:
                self.drive(0.0, 0.0)
                self.get_logger().error('Localization failed: timeout.')
                return False

            # --- motion ---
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
                    f'Leg {legs}: toward {math.degrees(rel):+.0f} deg '
                    f'(free space {free:.1f} m)')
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
                        # blocked leg: do not retry this direction
                        blocked = (blocked + [heading])[-6:]
                        stuck += 1
                        self.get_logger().warn(f'Leg {legs} blocked ({stuck} in a row).')
                    else:
                        blocked, stuck = [], 0
                        came_from = heading + math.pi
                    if stuck >= 3:
                        self.get_logger().warn('Tight space: short reverse.')
                        leg_start = (x, y)
                        stuck = 0
                        state = 'backup'
                    else:
                        state = 'choose'
                else:
                    # small correction to stay on the leg direction
                    err = math.atan2(math.sin(heading - yaw), math.cos(heading - yaw))
                    self.drive(v_max, max(-0.5, min(0.5, 1.0 * err)))
            else:  # backup: reverse 0.25 m if the space behind is free
                done = math.hypot(x - leg_start[0], y - leg_start[1])
                if done >= 0.25 or self.free_along(math.pi) < 0.25:
                    self.drive(0.0, 0.0)
                    blocked = []
                    state = 'choose'
                else:
                    self.drive(-0.1, 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)

            # --- convergence check, once per second ---
            # only estimates and particles that arrived AFTER the global initialization count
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
                    f'[{elapsed:4.0f} s] particles close to the estimate: {100 * frac:3.0f}%  '
                    f'driven: {travelled:.1f} m  '
                    f'(std dev x={sx:.2f} m, y={sy:.2f} m, yaw={math.degrees(syaw):.0f} deg)')
            if stable >= stable_needed and travelled >= min_travel:
                self.drive(0.0, 0.0)
                p = self.pose.pose.pose
                self.get_logger().info(
                    f'LOCALIZED in {elapsed:.1f} s ({travelled:.1f} m driven): '
                    f'x={p.position.x:.2f} m, y={p.position.y:.2f} m, '
                    f'yaw={math.degrees(self.yaw_of(p.orientation)):.0f} deg')
                return True
        return False

    def get_goal(self):
        gx = self.get_parameter('goal_x').value
        gy = self.get_parameter('goal_y').value
        gyaw = math.radians(self.get_parameter('goal_yaw').value)
        if math.isnan(gx) or math.isnan(gy):
            self.get_logger().info('Pick the goal in RViz with "Publish Point" and click on the map.')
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

    # 1. WAIT: AMCL active (we do not use setInitialPose: the pose is unknown)
    nav._waitForNodeToActivate('amcl')
    # 2-3. INIT + LOCALIZE
    node.init_global()
    if not node.localize():
        rclpy.shutdown()
        return
    # Nav2 active (localizer='robot_localization' skips waiting for a manual initial pose)
    nav.waitUntilNav2Active(localizer='robot_localization')

    # During exploration the pose was wrong: the lidar may have painted phantom
    # obstacles in the Nav2 costmaps. Clear them before navigating.
    nav.clearAllCostmaps()

    # 4. NAVIGATE
    goal = node.get_goal()
    node.get_logger().info(
        f'Navigating to x={goal.pose.position.x:.2f} m, y={goal.pose.position.y:.2f} m')
    t0 = time.time()
    nav.goToPose(goal)
    while not nav.isTaskComplete():
        fb = nav.getFeedback()
        if fb:
            node.get_logger().info(f'Distance remaining: {fb.distance_remaining:.2f} m',
                                   throttle_duration_sec=2.0)
        rclpy.spin_once(node, timeout_sec=0.1)

    # 5. ARRIVE
    result = nav.getResult()
    if result == TaskResult.SUCCEEDED:
        node.get_logger().info(f'GOAL REACHED in {time.time() - t0:.1f} s')
    else:
        node.get_logger().error(f'Navigation failed: {result}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
