"""Automatic benchmark (step 5 of the project).

Runs N trials in the same simulation. In each trial:
  1. teleports the robot to a random free pose (Gazebo set_pose service)
  2. global localization with GlobalLocalizer (same code as the main node)
  3. measures the error by comparing the AMCL estimate with the TRUE pose read from Gazebo
  4. navigates to a random free goal and measures time, arrival error and
     minimum distance from obstacles seen by the lidar
  5. saves a row in the CSV file

Usage (with the simulation already started by random_spawn.launch.py):
  ros2 run robot_localizer run_trials --ros-args -p trials:=10
"""
import csv
import math
import os
import random
import re
import subprocess
import time
from datetime import datetime

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

from robot_localizer.global_localizer import GlobalLocalizer
from robot_localizer.map_utils import random_free_pose

WORLD = 'room'
MODEL = 'turtlebot3_waffle'
NUMBER = r'-?\d+(?:\.\d+)?(?:e[-+]?\d+)?'


def gz_set_pose(x, y, yaw):
    """Teleports the robot in Gazebo."""
    req = (f'name: "{MODEL}", position: {{x: {x}, y: {y}, z: 0.01}}, '
           f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/set_pose',
                    '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '3000', '--req', req],
                   check=True, capture_output=True, text=True)


def gz_true_pose(retries=5):
    """True pose of the robot read from Gazebo: (x, y, yaw), or None if not available.

    Now and then "gz model" answers without the pose (or does not answer): retry a few
    times and, if it keeps failing, return None. The trial is then recorded as a
    measurement error instead of terminating the whole script."""
    for _ in range(retries):
        try:
            out = subprocess.run(['gz', 'model', '-m', MODEL, '-p'],
                                 check=True, capture_output=True, text=True,
                                 timeout=5).stdout
            lines = out.splitlines()
            for i, line in enumerate(lines):
                if 'Pose' in line and i + 2 < len(lines):
                    xyz = [float(v) for v in re.findall(NUMBER, lines[i + 1])]
                    rpy = [float(v) for v in re.findall(NUMBER, lines[i + 2])]
                    if len(xyz) >= 2 and len(rpy) >= 3:
                        return xyz[0], xyz[1], rpy[2]
        except (subprocess.SubprocessError, ValueError):
            pass
        time.sleep(0.5)
    return None


def save(path, fields, rows):
    """Rewrites the CSV with all the trials done so far."""
    with open(path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def angle_diff(a, b):
    return math.degrees(abs(math.atan2(math.sin(a - b), math.cos(a - b))))


def min_scan(node):
    s = node.scan
    if s is None:
        return float('inf')
    valid = [r for r in s.ranges if s.range_min < r < s.range_max]
    return min(valid) if valid else float('inf')


def main():
    rclpy.init()
    node = GlobalLocalizer()
    node.declare_parameter('trials', 10)
    node.declare_parameter('min_goal_distance', 1.5)   # m between start and goal
    node.declare_parameter('nav_timeout', 120.0)       # s
    node.declare_parameter('contact_distance', 0.17)   # m: below this threshold = possible contact
    trials = node.get_parameter('trials').value
    min_goal_dist = node.get_parameter('min_goal_distance').value
    nav_timeout = node.get_parameter('nav_timeout').value
    contact = node.get_parameter('contact_distance').value

    map_yaml = os.path.join(get_package_share_directory('robot_localizer'), 'maps', 'room.yaml')
    nav = BasicNavigator()
    nav._waitForNodeToActivate('amcl')
    nav2_ready = False

    out_path = os.path.expanduser(
        f'~/ros2_ws/trials_{datetime.now().strftime("%Y%m%d_%H%M")}.csv')
    fields = ['trial', 'start_x', 'start_y', 'start_yaw_deg', 'localized', 't_loc_s',
              'err_pos_m', 'err_yaw_deg', 'goal_x', 'goal_y', 'goal_reached', 't_nav_s',
              'err_arrival_m', 'min_obstacle_dist_m', 'possible_contact', 'note']
    rows = []
    stop = Twist()

    for k in range(1, trials + 1):
        node.get_logger().info(f'===== TRIAL {k}/{trials} =====')
        row = dict.fromkeys(fields, '')
        row['trial'] = k

        # 1. random pose
        sx, sy, syaw = random_free_pose(map_yaml)
        node.cmd_pub.publish(stop)
        gz_set_pose(sx, sy, syaw)
        node.wait(2.0)
        row.update(start_x=round(sx, 2), start_y=round(sy, 2),
                   start_yaw_deg=round(math.degrees(syaw)))

        # 2. global localization
        node.init_global()
        t0 = time.time()
        ok = node.localize()
        row['localized'] = 'yes' if ok else 'no'
        row['t_loc_s'] = round(time.time() - t0, 1)

        # 3. error with respect to the true pose
        true_pose = gz_true_pose()
        if true_pose is None:
            node.get_logger().warn('True pose not available from Gazebo: trial recorded '
                                   'as a measurement error.')
            row['note'] = 'measurement error (initial pose)'
            rows.append(row)
            save(out_path, fields, rows)
            continue
        tx, ty, tyaw = true_pose
        if node.pose is not None:
            p = node.pose.pose.pose
            row['err_pos_m'] = round(math.hypot(p.position.x - tx, p.position.y - ty), 3)
            row['err_yaw_deg'] = round(angle_diff(node.yaw_of(p.orientation), tyaw), 1)
        if not ok:
            rows.append(row)
            save(out_path, fields, rows)
            continue
        if not nav2_ready:
            nav.waitUntilNav2Active(localizer='robot_localization')
            nav2_ready = True

        # 4. random goal, at least min_goal_dist away from the start
        while True:
            gx, gy, gyaw = random_free_pose(map_yaml)
            if math.hypot(gx - tx, gy - ty) >= min_goal_dist:
                break
        row.update(goal_x=round(gx, 2), goal_y=round(gy, 2))
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.pose.position.x, goal.pose.position.y = gx, gy
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)

        # phantom obstacles painted in the costmaps while the pose was wrong
        nav.clearAllCostmaps()
        node.get_logger().info(f'Goal: x={gx:.2f} m, y={gy:.2f} m')
        t1 = time.time()
        nav.goToPose(goal)
        dmin = float('inf')
        while not nav.isTaskComplete():
            rclpy.spin_once(node, timeout_sec=0.1)
            dmin = min(dmin, min_scan(node))
            if time.time() - t1 > nav_timeout:
                nav.cancelTask()
        result = nav.getResult()
        node.cmd_pub.publish(stop)

        row['goal_reached'] = 'yes' if result == TaskResult.SUCCEEDED else 'no'
        row['t_nav_s'] = round(time.time() - t1, 1)
        final_pose = gz_true_pose()
        if final_pose is None:
            node.get_logger().warn('True final pose not available from Gazebo: '
                                   'arrival error not measured.')
            row['note'] = 'measurement error (final pose)'
        else:
            fx, fy, _ = final_pose
            row['err_arrival_m'] = round(math.hypot(fx - gx, fy - gy), 3)
        row['min_obstacle_dist_m'] = round(dmin, 3)
        row['possible_contact'] = 'yes' if dmin < contact else 'no'
        rows.append(row)
        save(out_path, fields, rows)      # save after every trial: nothing gets lost
        node.get_logger().info(f'Result of trial {k}: {row}')

    # 5. summary (the CSV is already saved)

    loc_ok = [r for r in rows if r['localized'] == 'yes'
              and r['err_pos_m'] != '' and r['err_pos_m'] <= 0.15]
    nav_ok = [r for r in rows if r['goal_reached'] == 'yes'
              and r['err_arrival_m'] != '' and r['err_arrival_m'] <= 0.15 and r['possible_contact'] == 'no']
    t_loc = [r['t_loc_s'] for r in loc_ok]
    node.get_logger().info('===== SUMMARY =====')
    node.get_logger().info(f'Correct localizations (error <= 15 cm): {len(loc_ok)}/{trials}')
    if t_loc:
        node.get_logger().info(f'Localization time: mean {sum(t_loc) / len(t_loc):.1f} s, '
                               f'max {max(t_loc):.1f} s')
    node.get_logger().info(f'Successful navigations (within 15 cm, no contacts): '
                           f'{len(nav_ok)}/{trials}')
    node.get_logger().info(f'Results saved in {out_path}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
