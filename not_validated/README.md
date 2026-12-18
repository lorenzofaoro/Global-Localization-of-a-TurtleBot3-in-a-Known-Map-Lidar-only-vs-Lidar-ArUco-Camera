# Developed but not validated

These improvements were written after the official runs, to address the failures observed in them,
but they were **never run in a full 10-trial benchmark**. They are not installed by `setup.py` and are
not part of the published results. Code comments and log messages in these files are in Italian (they are
kept exactly as written during development).

| Folder | Replaces | Change | Problem it targets |
|---|---|---|---|
| `lidar_v4/global_localizer.py` | `robot_localizer/global_localizer.py` | stationary refinement after convergence (5 × `request_nomotion_update`); `match_score()` ray-casts every second beam on the map and rejects the estimate (re-initializing AMCL) if fewer than 50 % of the beams match within 0.15 m | ~20 cm AMCL lag; false convergence (trial 7 of the lidar run) |
| `lidar_v4/amcl_global.yaml` | `config/amcl_global.yaml` | adds `controller_server.general_goal_checker.xy_goal_tolerance: 0.10` | navigations stopping 18–22 cm from the goal |
| `lidar_v4/random_spawn.launch.py` | `launch/random_spawn.launch.py` | recursive parameter merge (`deep_update`), needed for the nested goal checker block | |
| `camera_v3/camera_localizer.py` | `robot_localizer/camera_localizer.py` | ignores camera poses older than the last re-initialization; stationary refinement | stale camera pose accepted (trials 5, 10); 4–7° yaw lag after the turn |
| `camera_v4/camera_localizer.py` | `robot_localizer/camera_localizer.py` | v3 + a verification turn after a lidar-only convergence: accepted only if the camera confirms it (via `/aruco/pose`), otherwise `aruco_localizer` corrects AMCL and exploration resumes | convergence on the opposite corner when starting in a corner with no marker in view (trial 7 of the camera run) |

To try one, copy the file over the one it replaces in your workspace and rebuild. `lidar_v4` must be
installed as a whole (the launch file and the YAML go together).
