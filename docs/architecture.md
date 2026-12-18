# Architecture

## The environment

* **World** `worlds/room.sdf`: a 6 × 6 m room centred on the origin, walls 0.1 m thick and 0.5 m high,
  and four obstacles placed **asymmetrically** so that the lidar view is as unique as possible:

  | Obstacle | Shape | Centre (x, y) [m] | Size [m] | Colour |
  |---|---|---|---|---|
  | `box_big` | box | (1.6, 1.7) | 1.2 × 0.6 | red |
  | `cylinder` | cylinder | (−1.6, 1.2) | radius 0.35 | green |
  | `bar` | box rotated by 0.6 rad | (−1.2, −1.6) | 1.5 × 0.3 | blue |
  | `l_a` + `l_b` | L shape | (1.9, −1.2) and (1.525, −1.75) | 1.0 × 0.25 and 0.25 × 0.85 | yellow |

* **Map** `maps/room.pgm` + `room.yaml`: generated directly from the geometry of `room.sdf` (the
  environment is known, so no SLAM is needed). 0.05 m/pixel, 140 × 140 pixels (7 × 7 m), origin
  (−3.5, −3.5). If an obstacle changes, the map must be regenerated; on a real robot it would be built
  with SLAM Toolbox.
* **World with markers** `worlds/room_aruco.sdf` (Version B): same room, walls raised to 0.8 m and one
  ArUco panel across each outer corner, entirely above the lidar plane, so `room.pgm` is still valid.

The room is 6 × 6 m rather than larger on purpose: the TurtleBot3 lidar reaches 3.5 m, so in a small
room it almost always sees walls and obstacles.

## Launch files

| File | What it starts |
|---|---|
| `launch/random_spawn.launch.py` | picks a random free pose from the map (≥ 0.35 m from obstacles, random heading) and prints it; merges `config/amcl_global.yaml` into Nav2's `nav2_params.yaml` (temporary file); includes `nav2_bringup/tb3_simulation_launch.py` with our world, map and parameters. **No initial pose is given to AMCL.** Arguments: `random`, `x`, `y`, `yaw`, `headless` |
| `launch/aruco_spawn.launch.py` | same, with `room_aruco.sdf`, the robot model `urdf/waffle_camera.sdf.xacro` (passed as `robot_sdf`), a second `ros_gz_bridge` for the camera and the `aruco_localizer` node. Extra arguments: `use_aruco`, `aruco_mode` (`tiebreak` / `monitor`) |

## Nodes

### `global_localizer` (Version A)

State machine in `main()`:

1. **WAIT**: `BasicNavigator._waitForNodeToActivate('amcl')`.
2. **INIT**: calls `/reinitialize_global_localization` (particles spread over the whole map).
3. **LOCALIZE**: `localize()`, exploration in legs (`choose → turn → forward → choose …`, plus
   `backup` when stuck) while checking convergence once per second.
4. **NAVIGATE**: `waitUntilNav2Active(localizer='robot_localization')` (skips the wait for a manual
   initial pose), `clearAllCostmaps()`, `goToPose(goal)`; the goal comes from parameters or from a
   click with RViz "Publish Point".
5. **ARRIVE**: logs the result.

| Topic / service | Direction | Type |
|---|---|---|
| `/scan` | sub | `sensor_msgs/LaserScan` |
| `/odom` | sub | `nav_msgs/Odometry` |
| `/amcl_pose` | sub (transient local) | `geometry_msgs/PoseWithCovarianceStamped` |
| `/particle_cloud` | sub (sensor QoS) | `nav2_msgs/ParticleCloud` |
| `/clicked_point` | sub | `geometry_msgs/PointStamped` |
| `/cmd_vel` | pub | `geometry_msgs/Twist` |
| `/reinitialize_global_localization` | client | `std_srvs/Empty` |

| Parameter | Default | Meaning |
|---|---|---|
| `goal_x`, `goal_y`, `goal_yaw` | NaN, NaN, 0° | goal (NaN = pick it in RViz) |
| `cluster_radius`, `cluster_yaw_deg` | 0.25 m, 15° | neighbourhood of the estimate for the convergence test |
| `min_fraction`, `stable_checks` | 0.75, 3 | fraction of particle weight and consecutive checks |
| `leg_length`, `linear_speed`, `rotate_speed` | 1.5 m, 0.22 m/s, 0.6 rad/s | exploration motion |
| `min_travel` | 1.0 m | minimum distance driven before accepting convergence |
| `safety_distance`, `robot_half_width` | 0.35 m, 0.2 m | corridor check `free_along()` |
| `timeout` | 120 s | give up |

Key functions: `concentration()` (convergence measure), `free_along()` (free distance in a
robot-wide corridor), `open_direction()` (best direction every 5°, with penalties for the direction
it came from and for blocked ones).

### `aruco_localizer` (Version B)

For every image on `/camera/image_raw`:

1. convert to grayscale with NumPy (no `cv_bridge`), detect markers with `cv2.aruco`;
2. for each known marker with side ≥ 14 px: `estimate_robot_pose()`:
   `solvePnPGeneric(IPPE_SQUARE)` gives up to two 6-DoF solutions, 5 more seeds come from the apparent
   size and bearing; each seed is refined by `refine_planar()` (Levenberg–Marquardt on x, y, yaw,
   minimising the reprojection error of the 4 corners) and the best is kept:

   ```
   T_map_base = T_map_marker · inv(T_cam_marker) · inv(T_base_cam)
   ```
3. discard if RMS > 1.5 px or distance > `max_range` (4.5 m); keep the closest marker;
4. confirm when the last 2 estimates agree in position (tolerance 0.15 + 0.06 · d m);
5. publish on `/aruco/pose` (σ = 0.05 + 0.06 · d m, σ_yaw = 8° + 0.02 · d rad) and, in `tiebreak` mode,
   on `/initialpose` if AMCL is not converged (σ > 0.5 m) or disagrees (> 1.5 m or > 60°), with a 3 s
   cooldown.

Diagnostics every 5 s and a debug image in `/tmp/aruco_debug.png` every 3 s.

| Parameter | Default | Meaning |
|---|---|---|
| `markers_file` | `config/aruco_markers.yaml` | marker IDs, poses in the map, side length |
| `mode` | `tiebreak` | `tiebreak` corrects AMCL, `monitor` only logs |
| `camera_frame`, `base_frame` | `camera_rgb_optical_frame`, `base_footprint` | TF frames |
| `max_range`, `min_side_px`, `max_rms` | 4.5 m, 14 px, 1.5 px | acceptance thresholds |
| `confirm` | 2 | consecutive consistent images |
| `converged_sigma`, `disagree_dist`, `disagree_yaw_deg`, `cooldown` | 0.5 m, 1.5 m, 60°, 3 s | when to publish `/initialpose` |

### `camera_localizer` (Version B)

A subclass of `GlobalLocalizer` (the lidar node is reused unchanged; `main()` swaps the class in the
module and calls the original `main()`). It adds the **reconnaissance turn** `look_around()`
(`look_speed` 0.3 rad/s, at most 360°) before the lidar exploration, listens to `/initialpose` to know
when the camera has fixed the pose, and drops a previous camera fix at every re-initialization.

### Benchmarks: `run_trials` and `run_trials_camera`

See [results.md](results.md#method). `run_trials_camera` swaps `GlobalLocalizer` for
`CameraLocalizer` inside `run_trials`, so both versions are measured by the very same code.

## Robot model with camera

`urdf/waffle_camera.sdf.xacro` = `nav2_minimal_tb3_sim/urdf/gz_waffle.sdf.xacro` + one RGB `camera`
sensor named `rgb_camera` in `camera_link`: 960 × 720, horizontal FOV 1.047 rad (60°), 5 Hz, topic
`/camera/image_raw`, frame `camera_rgb_optical_frame`, placed at (0.069, −0.047, 0.117) m from
`base_footprint`.

## Configuration files

| File | Content |
|---|---|
| `config/amcl_global.yaml` | AMCL overrides (see [problems_and_solutions.md](problems_and_solutions.md#1-default-amcl-is-built-for-tracking-not-for-global-localization)) |
| `config/aruco_markers.yaml` | `DICT_4X4_50`, side 0.30 m, marker poses `[x, y, z, yaw]` (yaw = direction of the marker normal) |
| `config/aruco_camera_bridge.yaml` | `ros_gz_bridge` entries for the camera image and info |

## Offline tools (no ROS needed)

* `tools/gen_room_aruco.py room.sdf room_aruco.sdf aruco_markers.yaml`: builds the marker world from
  the plain room (needs `opencv-contrib`).
* `tools/test_aruco_offline.py`: renders the panels from 1000 random poses with an ideal pinhole
  camera, runs the real `aruco_localizer` geometry and prints the error by distance. Run it from the
  repository root: `W=960 python3 tools/test_aruco_offline.py`.
