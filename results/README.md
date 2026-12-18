# Benchmark results

| File | Version | Code |
|---|---|---|
| `trials_20261218_1849_lidar_only.csv` | A, lidar only: **official** | `global_localizer.py`, `run_trials.py`, `random_spawn.launch.py`, `config/amcl_global.yaml` |
| `trials_20261218_2000_lidar_camera.csv` | B, lidar + camera: **official** | as above + `aruco_localizer.py`, `camera_localizer.py`, `run_trials_camera.py`, `aruco_spawn.launch.py` |
| `trials_20261218_1949_lidar_camera_run1.csv` | B, first run, same code | |

Columns: `trial`, `start_x/start_y/start_yaw_deg` true start pose, `localized` (yes/no),
`t_loc_s` time to localize, `err_pos_m` / `err_yaw_deg` error of the AMCL estimate against Gazebo's
ground truth, `goal_x/goal_y`, `goal_reached` according to Nav2, `t_nav_s`, `err_arrival_m` distance
between the true final pose and the goal, `min_obstacle_dist_m` minimum lidar range during navigation,
`possible_contact` (< 0.17 m), `note`.

The files were rebuilt from the benchmark's terminal output, which prints every row: the values are
identical to the CSVs written on the test machine. The column names were translated from the original
Italian ones (`prova`, `localizzato`, `goal_raggiunto`, `err_arrivo_m`, `dist_min_ostacoli_m`,
`possibile_contatto`), the same translation applied to `run_trials.py`. Analysis: [../docs/results.md](../docs/results.md).
