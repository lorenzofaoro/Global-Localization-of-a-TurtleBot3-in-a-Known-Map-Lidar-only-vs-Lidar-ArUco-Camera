# Libraries and tools

Every entry below is actually imported or invoked by the code in this repository (checked against
the `import` statements and the launch files), or was used to develop and run it.

To print the exact versions installed on your machine:

```bash
lsb_release -d; python3 --version; gz sim --version
dpkg -l | grep -E "ros-jazzy-(navigation2|nav2-bringup|nav2-minimal-tb3-sim|ros-gz|rclpy) |python3-(opencv|numpy|yaml) "
```

## Platform

| Component | Version | Role |
|---|---|---|
| Ubuntu | 24.04 LTS (Noble) | operating system (dual boot on a Dell Inspiron 5502, no dedicated GPU) |
| Python | 3.12 (Ubuntu 24.04 system Python) | language of all nodes, launch files and tools |
| ROS 2 | Jazzy Jalisco (LTS) | middleware: nodes, topics, services, parameters, launch |
| Gazebo | Harmonic (the Gazebo release paired with Jazzy) | physics and sensor simulation (lidar, camera, odometry) |

## ROS 2 client libraries and message packages

| Package | Used in | For |
|---|---|---|
| `rclpy` (`Node`, QoS profiles, `rclpy.time.Time`) | all nodes | node API, subscriptions, publishers, service clients, parameters |
| `geometry_msgs` | all nodes | `PoseWithCovarianceStamped` (`/amcl_pose`, `/initialpose`, `/aruco/pose`), `PoseStamped` (goals), `PointStamped` (RViz "Publish Point"), `Twist` (`/cmd_vel`) |
| `sensor_msgs` | `global_localizer`, `aruco_localizer` | `LaserScan` (`/scan`), `Image` and `CameraInfo` (`/camera/...`) |
| `nav_msgs` | `global_localizer` | `Odometry` (`/odom`) |
| `nav2_msgs` | `global_localizer` | `ParticleCloud` (`/particle_cloud`), used by the convergence test |
| `std_srvs` | `global_localizer` | `Empty` service type of `/reinitialize_global_localization` (and `/request_nomotion_update` in v4) |
| `tf2_ros` (`Buffer`, `TransformListener`) | `aruco_localizer` | static transform `base_footprint → camera_rgb_optical_frame` |
| `launch`, `launch_ros` | launch files | `IncludeLaunchDescription`, `OpaqueFunction`, `DeclareLaunchArgument`, `Node` |
| `ament_index_python` | launch files, nodes | locating the installed `maps/`, `config/`, `worlds/`, `urdf/` |
| `lifecycle_msgs` (through `nav2_simple_commander`) | `BasicNavigator` | waiting until AMCL and the Nav2 lifecycle nodes are active |

## Navigation: Nav2

| Component | Role in the project |
|---|---|
| **AMCL** (`nav2_amcl`) | particle-filter localization on the known map; reconfigured for global localization (`config/amcl_global.yaml`), beam sensor model |
| map server | publishes `maps/room.yaml` / `room.pgm` |
| planner server and controller server | path planning and path following to the goal |
| global and local costmaps | obstacle inflation; cleared with `clearAllCostmaps()` after localization |
| lifecycle manager | brings the Nav2 nodes up (failures here were the sign of duplicated simulations) |
| `nav2_bringup` | `tb3_simulation_launch.py` and the default `nav2_params.yaml`, which our launch files extend |
| `nav2_simple_commander` | `BasicNavigator`: `goToPose`, `isTaskComplete`, `getFeedback`, `cancelTask`, `clearAllCostmaps`, `waitUntilNav2Active` |

## Simulation

| Package / tool | Role |
|---|---|
| Gazebo Harmonic (`gz sim`) | the world `worlds/room.sdf` / `room_aruco.sdf` (plugins Physics, UserCommands, SceneBroadcaster, Sensors with ogre2, Imu) |
| `ros_gz_sim` | spawning the robot (via `nav2_bringup`) |
| `ros_gz_bridge` (`parameter_bridge`) | Gazebo ↔ ROS 2 topics; a second bridge for the added RGB camera (`config/aruco_camera_bridge.yaml`) |
| `nav2_minimal_tb3_sim` | TurtleBot3 Waffle model (lidar 3.5 m, depth camera, IMU, diff drive) and its bridge configuration |
| `xacro` | processing `urdf/waffle_camera.sdf.xacro` |
| Gazebo CLI: `gz service .../set_pose`, `gz model -p` | teleporting the robot and reading the ground-truth pose in the benchmark (called with Python's `subprocess`) |

## Computer vision and numerics

| Library | Version | Used for |
|---|---|---|
| **OpenCV** (`cv2`, Ubuntu package `python3-opencv`) | 4.6.0 on Ubuntu 24.04, includes the contrib `aruco` module | `cv2.aruco` marker detection (`DICT_4X4_50`, sub-pixel corners, tuned adaptive threshold), `solvePnPGeneric` with `SOLVEPNP_IPPE_SQUARE`, `Rodrigues`, `undistortPoints`, `cvtColor`, `drawDetectedMarkers`, `imwrite`. The node supports both the 4.6 API (`DetectorParameters_create`, `detectMarkers`) and the ≥ 4.7 API (`ArucoDetector`) |
| **NumPy** (`python3-numpy`) | Ubuntu 24.04 package (1.26 series) | homogeneous transforms, projection, Levenberg–Marquardt refinement, image buffer → array conversion (no `cv_bridge` needed) |
| **PyYAML** (`python3-yaml`) | Ubuntu 24.04 package (6.0 series) | reading/merging Nav2 parameter files and the marker table, reading the map metadata |
| Python standard library | 3.12 | `math`, `time`, `random`, `csv`, `datetime`, `subprocess`, `re`, `tempfile`, `collections.deque`, `xml.etree` (offline test) |

## Development tools

| Tool | Use |
|---|---|
| **colcon** (`ros-dev-tools`) | building the `ament_python` package (`colcon build --symlink-install`) |
| **RViz2** | visualizing map, costmaps, scan, particle cloud, `/aruco/pose`; "Publish Point" to pick a goal |
| `ros2` CLI | `ros2 launch`, `ros2 run`, `ros2 node list`, `ros2 topic echo`, `ros2 daemon stop` |
| **Visual Studio Code** (installed from the `.deb` package, not the snap, to keep the ROS environment) | editing |
| Git / GitHub | version control and publication |
| **Claude** (Anthropic) | AI programming assistant: wrote and revised the code and the documentation following Lorenzo's decisions and the results of his test runs |

## References

* ROS 2 Jazzy documentation: <https://docs.ros.org/en/jazzy/>
* Nav2 documentation (AMCL parameters, Simple Commander API): <https://docs.nav2.org/>
* Gazebo Harmonic documentation: <https://gazebosim.org/docs/harmonic/>
* OpenCV ArUco tutorial: <https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html>
* S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005: Monte Carlo localization,
  KLD sampling, beam and likelihood-field sensor models, which AMCL implements.
* S. Garrido-Jurado et al., "Automatic generation and detection of highly reliable fiducial markers
  under occlusion", *Pattern Recognition* 47(6), 2014: the ArUco markers.
