# Development history

All on 17–18 December 2026, on Ubuntu 24.04 with ROS 2 Jazzy.

| Step | What | Outcome |
|---|---|---|
| 0 | Free disk space, install ROS 2 Jazzy, Gazebo Harmonic, Nav2, TurtleBot3 simulation, VS Code; talker/listener and the Nav2 TurtleBot3 demo | working toolchain |
| 1 | `worlds/room.sdf`: 6 × 6 m room with asymmetric obstacles | ![](images/gazebo_room.png) |
| 2 | `maps/room.pgm` generated from the world geometry; robot + Nav2 in the room | navigation with a manual initial pose |
| 3 | `random_spawn.launch.py`: random start pose, AMCL parameters merged | |
| 4 | `global_localizer.py`, rotation in place only (code not kept) | first full test from the centre: 5 cm, 5.3 s, goal in 9.8 s |
| 4b | convergence test on `/particle_cloud`; AMCL for global localization | problems 1–2 |
| 5a | "cross" exploration (`history/global_localizer_v1_cross.py`) | slow/wrong from corners (problems 4–5) |
| 5b | legs toward open space + stricter likelihood model (`history/global_localizer_v2_legs.py`, `history/amcl_global_v2_strict_likelihood.yaml`) | cylinder/box confusion (problem 7) |
| 5c | beam sensor model | first 6 trials 6/6, 14.7 s |
| 5d | shared corridor check, anti-blocking, `clearAllCostmaps`, robust benchmark (current `global_localizer.py`) | run 3: 9/10, 10.0 s; **official run 1849: 9/10, 14.6 s, nav 7/10** |
| 5e | v4: refinement, ray-cast check, goal tolerance 0.10 m | developed, **not validated** |
| 6a | ArUco corner markers, RGB camera, `aruco_localizer` at 1280 × 960, offline test | ~1.8 fps in Gazebo, nothing confirmed |
| 6b | 960 × 720, position-only consistency, diagnostics | |
| 6c | reconnaissance turn, `camera_localizer` (Lorenzo's idea) | marker at 2.8 m, localized in 7.5 s with 0 m driven |
| 6d | `run_trials_camera` | run 1949: 7/10, 0 wrong convergences; **official run 2000: 7/10, 10.6 s, nav 8/10** |
| 6e | camera v3 (stale fixes, refinement) and v4 (verification turn) | developed, **not validated** |

## Where the code of each stage lives

* Official versions: the package itself (`robot_localizer/`, `launch/`, `config/`, …).
* Earlier versions, kept to compare in the report: [`../history/`](../history/README.md).
* Later improvements without a validation run: [`../not_validated/`](../not_validated/README.md).
