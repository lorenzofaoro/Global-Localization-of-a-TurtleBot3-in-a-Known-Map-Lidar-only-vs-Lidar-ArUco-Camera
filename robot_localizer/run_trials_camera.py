"""Automatic benchmark of the camera + lidar version: like run_trials, but every trial uses
CameraLocalizer (reconnaissance turn with the ArUco markers) instead of GlobalLocalizer.

Same random poses, same measurements and same CSV format (trials_YYYYMMDD_HHMM.csv),
so the results compare directly with the lidar-only ones.

Usage (with the simulation already started by aruco_spawn.launch.py):
  ros2 run robot_localizer run_trials_camera --ros-args -p trials:=10
"""
import robot_localizer.run_trials as rt
from robot_localizer.camera_localizer import CameraLocalizer


def main():
    # run_trials creates the node with the name GlobalLocalizer of its module:
    # replace it with the camera version and reuse everything else.
    rt.GlobalLocalizer = CameraLocalizer
    rt.main()


if __name__ == '__main__':
    main()
