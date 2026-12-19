# Global localization of a TurtleBot3 in a known room

**ROS 2 Jazzy · Nav2 (AMCL) · Gazebo Harmonic · Python**

A TurtleBot3 Waffle is dropped at an **unknown random pose** inside a known 6 × 6 m room. It has to
work out where it is (the "kidnapped robot" / global localization problem) using a particle filter
(AMCL), and then drive to a goal with Nav2 without touching anything.

The project comes in two versions, both tested with the same automatic 10-trial benchmark against
the ground-truth pose read from Gazebo:

| | **Version A: lidar only** | **Version B: lidar + camera (ArUco corner markers)** |
|---|---|---|
| Sensors | 360° 2D lidar + odometry | same + an RGB camera added to the robot model |
| Strategy | AMCL spread over the whole map, then the robot explores in straight "legs" toward the most open direction until the particles agree | a slow reconnaissance turn on the spot: as soon as the camera sees one of the four corner markers, AMCL is seeded with the camera pose; falls back to Version A if no marker is seen |

![The simulated room in Gazebo Harmonic](docs/images/gazebo_room.png)
*The room in Gazebo: 6 × 6 m, four obstacles placed asymmetrically on purpose (red box, green cylinder, blue bar, yellow L) so that the lidar view differs from place to place.*

---

## Results at a glance

Official runs (10 random start poses and 10 random goals each, same AMCL and Nav2 configuration).
Full tables and analysis: [docs/results.md](docs/results.md). Raw data: [results/](results/).

| Metric | A: lidar only (`trials_20261218_1849`) | B: lidar + camera (`trials_20261218_2000`) |
|---|---|---|
| Localized within 15 cm | **9 / 10** | 7 / 10 |
| Mean time to localize (correct trials) | 14.6 s | **10.6 s** |
| Mean position error (correct trials) | 8.0 cm | **3.8 cm** |
| Distance driven to localize | 1.0–3.3 m | **0 m** whenever a marker was seen |
| Wrong convergences (> 0.5 m) | 1 (trial 7, 1.5 m) | 1 (trial 7, 5.4 m: NW corner, no marker visible) |
| Navigation success (≤ 15 cm, no contact) | 7 / 10 | **8 / 10** |
| Contacts with obstacles | 0 | 0 |

**Key finding.** Whenever the camera saw a marker, localization was correct every time:
**13 out of 13 trials** over two camera runs, error **1.9–7.1 cm**, without the robot moving at all
(mean 7.4 s in the official run). The remaining failures of Version B are the trials where no marker
entered the camera frame and the robot fell back to the lidar-only strategy, inheriting its
weaknesses (the ~20 cm AMCL lag after driving, and the corner symmetry of trial 7).

![Comparison of the two official runs](docs/images/results_comparison.png)

---

## How it works

```
Gazebo Harmonic ──/scan, /odom, /camera/image_raw──► ros_gz_bridge ──► ROS 2
                                                                         │
   ┌────────────────────────── AMCL (Nav2) ◄── /initialpose ── aruco_localizer (Version B)
   │ /particle_cloud, /amcl_pose                                          ▲
   ▼                                                                      │ /camera/image_raw
global_localizer / camera_localizer (this package)                        │
   │  1. WAIT      AMCL active                                            │
   │  2. INIT      /reinitialize_global_localization: particles everywhere│
   │  3. LOCALIZE  B: reconnaissance turn (camera)   A: exploration legs (lidar)
   │               until ≥ 75 % of the particle weight is within 0.25 m / 15° of the estimate
   │  4. NAVIGATE  clearAllCostmaps(), then Nav2 goToPose(goal)
   ▼  5. ARRIVE    report result
Nav2 planner + controller ──/cmd_vel──► Gazebo
```

Details on every node, topic, parameter and the camera geometry: [docs/architecture.md](docs/architecture.md).

---

## Problems we hit and how we solved them

Getting a reliable global localization took many iterations. Each step below was driven by a
failure observed in simulation; the full story, with the reasoning behind each choice and
screenshots, is in **[docs/problems_and_solutions.md](docs/problems_and_solutions.md)**.

![RViz after a failed localization: phantom obstacles in the costmaps and scattered particles](docs/images/rviz_costmap_particles.png)
*What a failed global localization looks like in RViz (robot stuck in the pocket of the yellow L,
problems 7 and 8): the AMCL particles (green) are scattered over the whole room and the costmaps are
full of phantom obstacles painted by the lidar while the pose was wrong.*

| # | Problem observed | Root cause | Solution |
|---|---|---|---|
| 1 | With Nav2's default AMCL the cloud split in two and picked the wrong one (timeout at 120 s) | 2000 particles and no recovery are tuned for *tracking*, not for global localization | `config/amcl_global.yaml`: 8000/1000 particles, recovery (`alpha_slow` 0.001, `alpha_fast` 0.1), updates every 0.1 m / 0.1 rad |
| 2 | Robot correctly localized but the node never noticed | AMCL's covariance includes the random recovery particles and stays above 1 m | Own convergence test on `/particle_cloud`: ≥ 75 % of the weight within 0.25 m and 15°, for 3 consecutive checks |
| 3 | Spinning in place did not help | The lidar already sees 360°: rotating adds no new information | Move to a different viewpoint instead of spinning |
| 4 | From a corner, AMCL often chose the **opposite corner** | With a 3.5 m lidar range a corner shows only two perpendicular walls, identical in all four corners | Explore toward the open space (from a corner = toward the centre, where the view is unique) |
| 5 | The first "cross" exploration was slow from corners | Half of the cross arms hit the walls; the robot barely moved and kept seeing the same ambiguous corner | Replaced by "legs" toward the most open direction, penalising the direction it came from |
| 6 | Cylinder mistaken for the corner of the red box | The `likelihood_field` sensor model only checks how close each lidar point is to *any* obstacle; points inside a solid obstacle score perfectly, so shape is ignored | Switched to the **beam** model (ray casting), 60 beams |
| 7 | Endless zero-length legs inside the L-shaped pocket (timeout) | Direction choice (±15° fan) and safety stop (±30° cone) used different geometry | One shared `free_along()` corridor check for both, blocked-direction memory, short reverse after 3 blocked legs |
| 8 | Phantom obstacles in the costmaps made Nav2 plan strange paths | While the pose was still wrong, the lidar painted obstacles in the wrong place | `nav.clearAllCostmaps()` right before sending the goal |
| 9 | `run_trials` crashed in the middle of a run | `gz model` occasionally answered without the pose | Retries with timeout, trial marked as measurement error, CSV saved after every trial |
| 10 | "Failed" navigations stopping 17–22 cm from the goal | Nav2's default `xy_goal_tolerance` is 0.25 m | Identified; tolerance 0.10 m prepared in the not-yet-validated v4 |
| 11 | ~20 cm error with an exact yaw | AMCL lags behind (updates only every 0.1 m) and the robot stops as soon as convergence is declared | Identified; stationary refinement with `request_nomotion_update` prepared in v4 |
| 12 | False convergence (77–85 % of the particles on a wrong pose) | "Particles agree" measures confidence, not correctness | Identified; ray-cast map check of the scan prepared in v4 |
| 13 | Corner ambiguity cannot be solved by the lidar alone | Geometric symmetry of the room seen from a corner | **Version B**: one distinct ArUco marker per outer-wall corner |
| 14 | The Waffle model has no usable colour camera | `nav2_minimal_tb3_sim`'s Waffle has only a depth camera (cannot see a printed marker), and it is not bridged | Copy of the model with an RGB camera, passed through the `robot_sdf` launch argument, plus a second `parameter_bridge` |
| 15 | Markers not detected beyond ~4 m; PnP pose off by metres at distance | Default adaptive-threshold windows too large; a small far marker's tilt is ill-conditioned | Smaller threshold windows; planar refinement (x, y, yaw only) with Levenberg–Marquardt |
| 16 | Every marker detection was rejected during rotation | Consistency check compared yaw between frames while the robot was rotating | Compare position only, 2 consistent frames |
| 17 | Camera at only ~1.8 fps on the laptop | 1280 × 960 rendering too heavy without a GPU | 960 × 720 with a 4.5 m maximum range |
| 18 | Camera sees only 60° ahead: a marker may never be in view | Lidar is 360°, camera is not | **Reconnaissance turn** (Lorenzo's idea): a slow full turn at 17°/s before exploring |

---

## Repository layout

```
robot_localizer/                 ROS 2 ament_python package (clone it into ~/ros2_ws/src)
├── robot_localizer/             nodes (exact versions used for the official results)
│   ├── global_localizer.py      Version A: global localization + navigation
│   ├── run_trials.py            Version A: automatic benchmark → results CSV
│   ├── aruco_localizer.py       Version B: marker detection → robot pose → /initialpose
│   ├── camera_localizer.py      Version B: reconnaissance turn, extends global_localizer
│   ├── run_trials_camera.py     Version B: same benchmark with camera_localizer
│   └── map_utils.py             PGM map reader, random free pose
├── launch/
│   ├── random_spawn.launch.py   Version A: room + Waffle at a random pose + Nav2
│   └── aruco_spawn.launch.py    Version B: room with markers + Waffle with RGB camera + Nav2 + aruco_localizer
├── config/                      amcl_global.yaml, aruco_markers.yaml, aruco_camera_bridge.yaml
├── worlds/                      room.sdf, room_aruco.sdf
├── maps/                        room.pgm / room.yaml (built from the world geometry, 0.05 m/px)
├── urdf/                        waffle_camera.sdf.xacro (Waffle + RGB camera)
├── tools/                       gen_room_aruco.py, test_aruco_offline.py (offline, no ROS needed)
├── results/                     CSVs of the official runs (and the first camera run)
├── docs/                        architecture, problems & solutions, results, libraries, history
├── not_validated/               improvements developed but NOT validated (see below)
└── history/                     earlier versions, kept for the report
```

> Files in `not_validated/` and `history/` are archived exactly as they were written during
> development, so their code comments and log messages are still in Italian.

---

## Installation

Tested on **Ubuntu 24.04 LTS** with **ROS 2 Jazzy** and **Gazebo Harmonic**, on a laptop without a
dedicated GPU.

1. Install ROS 2 Jazzy following the [official guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
   (`ros-jazzy-desktop` and `ros-dev-tools`), then the simulation and navigation stack.
   Run the `sudo` commands one line at a time:

   ```bash
   sudo apt install ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim
   sudo apt install python3-opencv python3-numpy python3-yaml
   ```

2. Create the workspace and build the package:

   ```bash
   mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
   git clone https://github.com/lorenzofaoro/Global-Localization-of-a-TurtleBot3-in-a-Known-Map-Lidar-only-vs-Lidar-ArUco-Camera.git robot_localizer
   cd ~/ros2_ws && colcon build --symlink-install --packages-select robot_localizer
   source install/setup.bash
   ```

## Running

Always close any previous simulation first: duplicated Nav2 nodes make the lifecycle manager fail.

```bash
pkill -f "gz sim"; pkill -f ros2
```

**Version A, lidar only**

```bash
# terminal 1: room, Waffle at a random pose, Nav2 + RViz (no initial pose is given to AMCL)
ros2 launch robot_localizer random_spawn.launch.py
# terminal 2: localize, then go to the goal (omit goal_x/goal_y to click it in RViz with "Publish Point")
ros2 run robot_localizer global_localizer --ros-args -p goal_x:=-2.3 -p goal_y:=-2.3
# or the automatic benchmark (writes ~/ros2_ws/trials_YYYYMMDD_HHMM.csv)
ros2 run robot_localizer run_trials --ros-args -p trials:=10
```

**Version B, lidar + camera**

```bash
# terminal 1: room with ArUco corner markers, Waffle with RGB camera, Nav2, aruco_localizer
ros2 launch robot_localizer aruco_spawn.launch.py
# terminal 2
ros2 run robot_localizer camera_localizer --ros-args -p goal_x:=1.5 -p goal_y:=-0.5
# or the automatic benchmark
ros2 run robot_localizer run_trials_camera --ros-args -p trials:=10
```

Useful launch arguments: `random:=false x:=… y:=… yaw:=…` (fixed start), `headless:=True`
(no Gazebo GUI), and for Version B `aruco_mode:=monitor` (the camera only logs, never corrects
AMCL) or `use_aruco:=false`.

---

> **Reproducibility note.** The package contains exactly the code that produced the official results.
> For publication, code comments, log messages and CSV column names were translated from Italian to
> English; an automatic comparison of the Python syntax trees (with string literals and diagnostic counter names masked)
> confirms that the program logic is unchanged.

## Libraries and tools

Full list with the exact role of each component: [docs/libraries_and_tools.md](docs/libraries_and_tools.md).

| Area | Used |
|---|---|
| OS / language | Ubuntu 24.04 LTS, Python 3.12 |
| Middleware | ROS 2 Jazzy Jalisco: `rclpy`, `tf2_ros`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `nav2_msgs`, `std_srvs`, `launch`, `launch_ros`, `ament_index_python` |
| Navigation | Nav2: AMCL, map server, planner, controller, costmaps, lifecycle manager; `nav2_simple_commander` (`BasicNavigator`), `nav2_bringup` |
| Simulation | Gazebo Harmonic, `ros_gz_sim`, `ros_gz_bridge`, `nav2_minimal_tb3_sim` (TurtleBot3 Waffle model), `xacro` |
| Vision | OpenCV 4.6 (`cv2.aruco`, `solvePnPGeneric` with IPPE_SQUARE), NumPy |
| Other | PyYAML, `csv`, `subprocess` (Gazebo `gz service` / `gz model` CLI) |
| Tools | colcon, RViz2, VS Code, Git; Claude (Anthropic) as AI programming assistant |

---

## Limitations and future work

* **Developed but not validated** (code in [`not_validated/`](not_validated/README.md),
  never run in a full 10-trial benchmark, so not part of the results above):
  * *lidar v4*: stationary refinement with `request_nomotion_update`, ray-cast map check that rejects
    a false convergence and restarts global localization, Nav2 goal tolerance 0.10 m;
  * *camera v3*: ignore camera poses older than the last re-initialization, stationary refinement;
  * *camera v4*: verification turn after a lidar-only convergence (the camera must confirm it).
* From the exact corners the camera (0.12 m high, 960 × 720) sees no usable marker: its own corner
  marker is too close to fit in the vertical field of view and the others are farther than 4.5 m.
  Possible fixes: markers also in the middle of the walls, a higher or upward-tilted camera, or a
  higher resolution on better hardware.
* Simulation only; the map is generated from the world geometry instead of SLAM.

## Credits

* **Lorenzo Faoro**: project definition, design decisions, every simulation run and the analysis of
  the results. Several key ideas are his: the first "cross" exploration, placing the markers only
  on the outer-wall corners, the reconnaissance turn so that the camera can frame a marker, the
  choice of the exploration strategy and of the AMCL changes, and which runs to use as official results.
* The code was written with the help of **Claude** (Anthropic) as an AI programming assistant.
* `urdf/waffle_camera.sdf.xacro` is derived from `nav2_minimal_tb3_sim/urdf/gz_waffle.sdf.xacro`
  (Apache-2.0, Open Navigation / Open Source Robotics Foundation): the only change is the added RGB camera.

## License

[MIT](LICENSE), except the third-party file noted above, which keeps its Apache-2.0 license.
