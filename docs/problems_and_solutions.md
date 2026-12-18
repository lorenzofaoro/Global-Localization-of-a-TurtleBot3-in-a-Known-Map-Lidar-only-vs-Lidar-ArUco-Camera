# Problems and solutions

This is the development log of the localization part of the project, written as a sequence of
problems. For each one: what we observed, why it happened, what we changed and **why that choice
rather than another**. Numbers come from runs in Gazebo; file names refer to this repository.

Contents

* [Part 1: lidar-only global localization](#part-1-lidar-only-global-localization)
  1. [Default AMCL is built for tracking, not for global localization](#1-default-amcl-is-built-for-tracking-not-for-global-localization)
  2. [Localized, but the node did not notice](#2-localized-but-the-node-did-not-notice)
  3. [Spinning in place adds no information](#3-spinning-in-place-adds-no-information)
  4. [The four corners look the same](#4-the-four-corners-look-the-same)
  5. [The "cross" exploration and its limits](#5-the-cross-exploration-and-its-limits)
  6. [Exploring in "legs" toward the open space](#6-exploring-in-legs-toward-the-open-space)
  7. [The cylinder mistaken for the corner of a box: likelihood field vs beam model](#7-the-cylinder-mistaken-for-the-corner-of-a-box-likelihood-field-vs-beam-model)
  8. [Stuck in the L-shaped pocket](#8-stuck-in-the-l-shaped-pocket)
  9. [Phantom obstacles in the costmaps](#9-phantom-obstacles-in-the-costmaps)
  10. [The benchmark crashing on a Gazebo call](#10-the-benchmark-crashing-on-a-gazebo-call)
  11. [Arriving 20 cm from the goal: Nav2 goal tolerance](#11-arriving-20-cm-from-the-goal-nav2-goal-tolerance)
  12. [20 cm error with a perfect yaw: AMCL lag](#12-20-cm-error-with-a-perfect-yaw-amcl-lag)
  13. [False convergence](#13-false-convergence)
* [Part 2: adding a camera and ArUco markers](#part-2-adding-a-camera-and-aruco-markers)
  14. [Why markers, and why only in the corners](#14-why-markers-and-why-only-in-the-corners)
  15. [The Waffle has no usable colour camera](#15-the-waffle-has-no-usable-colour-camera)
  16. [Markers missed at distance, and pose errors of metres](#16-markers-missed-at-distance-and-pose-errors-of-metres)
  17. [Too slow at 1280 × 960](#17-too-slow-at-1280--960)
  18. [Every detection rejected while rotating](#18-every-detection-rejected-while-rotating)
  19. [The camera sees only 60°: the reconnaissance turn](#19-the-camera-sees-only-60-the-reconnaissance-turn)
  20. [Stale camera poses and the corner blind spot](#20-stale-camera-poses-and-the-corner-blind-spot)
* [Practical issues along the way](#practical-issues-along-the-way)

---

## Part 1: lidar-only global localization

The robot (TurtleBot3 Waffle, 360° lidar with 3.5 m range) starts at a random free pose. AMCL is
**not** given an initial pose: the node calls `/reinitialize_global_localization`, which spreads the
particles uniformly over the whole map, and then has to make them converge on the true pose.

![RViz: map, inflated costmaps, lidar points (red) and AMCL particles (green)](images/rviz_map_laser.png)
*RViz view used throughout the project: the static map (black), the inflated costmaps (purple and
cyan), the lidar scan (red dots) and the AMCL particles (green).*

### 1. Default AMCL is built for tracking, not for global localization

**Observed.** First test with Nav2's default AMCL parameters: the particle cloud split into two
groups and kept the wrong one; after 120 s the node gave up.

![Early test: particles spread over several hypotheses](images/rviz_spread_particles.png)
*Early test: the particles (green) are still scattered over several places of the room.*

**Why.** Nav2's defaults (`max_particles` 2000, `min_particles` 500, `recovery_alpha_slow/fast` 0)
assume that the initial pose is roughly known and the filter only has to *track* it. Spread over a
6 × 6 m room with all possible headings, 2000 particles are too sparse to have one close to the truth,
and with recovery disabled the filter can never escape a wrong hypothesis once the right one has died.

**Solution** (`config/amcl_global.yaml`, merged on top of the Nav2 defaults by the launch file):

| Parameter | Default | Project | Reason |
|---|---|---|---|
| `max_particles` | 2000 | 8000 | cover the whole room at start-up |
| `min_particles` | 500 | 1000 | keep alternative hypotheses alive after convergence |
| `recovery_alpha_slow` | 0.0 | 0.001 | enable recovery from a wrong hypothesis |
| `recovery_alpha_fast` | 0.0 | 0.1 | inject random particles when the measurement likelihood drops |
| `update_min_d` | 0.25 m | 0.1 m | more filter updates while moving |
| `update_min_a` | 0.2 rad | 0.1 rad | more filter updates while turning |
| `laser_max_range` | 100 m | 3.5 m | the real range of the TurtleBot3 lidar |

**Why this and not something else.** We kept AMCL (instead of writing our own filter or using a
different localization package) because it is the standard Nav2 component and it is what a real
robot stack would run; the project is about *using* it correctly for a harder task than usual.

### 2. Localized, but the node did not notice

**Observed.** With the new parameters the lidar scan overlapped the map perfectly in RViz, yet the
node kept waiting: the standard deviation reported by AMCL stayed above 1 m.

**Why.** The covariance on `/amcl_pose` is computed over **all** particles, including the random ones
continuously injected by the recovery mechanism we had just enabled. The main cluster can be a few
centimetres wide while the covariance stays large.

**Solution.** `global_localizer.py` subscribes to `/particle_cloud` and computes its own measure,
`concentration()`: the **weighted fraction of particles within 0.25 m and 15° of the AMCL estimate**.
The robot is declared localized when this fraction is **≥ 75 % for 3 consecutive checks** (one check
per second), and only using particles and poses that arrived *after* the global re-initialization.

**Why.** It measures what we actually care about, "how much of the belief sits on one pose", and is
insensitive to a few percent of random recovery particles. All thresholds are ROS parameters
(`cluster_radius`, `cluster_yaw_deg`, `min_fraction`, `stable_checks`).

### 3. Spinning in place adds no information

**Observed.** The first strategy was "rotate on the spot until AMCL converges". It worked from the
centre of the room (first full test: 5 cm error, localized in 5.3 s, goal reached in 9.8 s), but
not from many other places.

**Why.** The lidar already sees 360°. Rotating does not show anything new: it only triggers AMCL
updates (which are gated on movement). The information that disambiguates the pose can only come
from **seeing the room from a different place**.

**Decision.** The robot has to translate, not just rotate. This led to the exploration strategies below.

### 4. The four corners look the same

**Observed.** Starting near a corner, AMCL sometimes converged on the **opposite corner** with 85 % of
the particles; from inside the L-shaped pocket it stayed undecided between two hypotheses
(standard deviation in y ≈ 2 m) for more than 90 s and 14 m of driving.

![Several particle clusters surviving in different corners](images/rviz_corner_hypotheses.png)
*Several clusters of particles (green) survive in different corners: from a corner, the lidar
mostly sees two perpendicular walls, which look the same in every corner.*

**Why.**

* The lidar reaches 3.5 m; from a corner the opposite walls (about 6 m away) are out of range. The
  robot sees mainly **two perpendicular walls**, and that view is identical in all four corners.
  Only a nearby obstacle tells the corners apart, and it covers few beams.
* Nav2's default sensor model (`z_hit` 0.5, `z_rand` 0.5) attributes half of the probability to
  random readings, so a beam that contradicts the map is barely penalised and the wrong corner loses
  weight slowly.

**Options considered** (decision taken by Lorenzo):

| Option | Pros | Cons |
|---|---|---|
| A. Make corners distinguishable in the map (extra obstacles) | removes the ambiguity at the root | makes the *environment* easier instead of improving the *algorithm*; earlier tests no longer comparable |
| B. Explore toward the open space | from the centre the lidar sees all four walls and all obstacles: a unique view | the motion part of the node must be rewritten |
| C. Stricter AMCL sensor model | no code, only YAML | alone it cannot fix a geometric symmetry; a too strict model may converge early on the wrong pose |
| Active localization (go where hypotheses disagree most) | elegant | too complex for the gain |

**Decision: B + C**, keeping the map unchanged (it already had asymmetric obstacles: the problem is
the point of view). Option A was kept as a fallback, and it came back later in a cleaner form as the
camera + marker extension (Part 2).

### 5. The "cross" exploration and its limits

The first exploration strategy, proposed by Lorenzo, was a **cross**: forward and back along one
axis, rotate 90°, forward and back along the other axis, so that the robot sees the room from several
points (`history/global_localizer_v1_cross.py`).

**Observed.** It worked from the middle of the room but was slow or wrong from the corners.

**Why.** Near a corner, half of the cross arms point into the walls: the robot stops at the safety
distance after a few centimetres, moves very little and keeps seeing the same ambiguous corner.

### 6. Exploring in "legs" toward the open space

**Solution** (`global_localizer.py`, `localize()`): the robot drives in **legs**. Each leg it

1. evaluates directions every 5° around itself and chooses the one with the most free space
   (`open_direction()`);
2. turns toward it and drives straight for up to `leg_length` = 1.5 m, or until an obstacle is
   closer than `safety_distance` = 0.35 m;
3. chooses the next leg, with the direction it came from penalised (score × 0.3 within ±40°) so that
   it does not go back to the ambiguous spot.

It stops as soon as the convergence test of problem 2 holds **and** it has driven at least
`min_travel` = 1 m, so that it never trusts a single ambiguous view. Linear speed 0.22 m/s
(the Waffle's maximum is 0.26 m/s).

**Why.** From a corner the most open direction points to the centre of the room, which is exactly
where the lidar view becomes unique. The rule is simple, needs no map knowledge and works from any
start pose.

At the same time the sensor model was made stricter (option C): `z_hit` 0.8, `z_rand` 0.2,
`sigma_hit` 0.1, `laser_max_range` 3.5 (`history/amcl_global_v2_strict_likelihood.yaml`).

### 7. The cylinder mistaken for the corner of a box: likelihood field vs beam model

**Observed.** The robot started next to the green cylinder, but AMCL became convinced it was at the
corner of the red box, even though the round arc of the cylinder was clearly visible in the scan.

**Why.** Nav2's default `likelihood_field` model scores each lidar point by its distance from the
nearest occupied cell of the map, **without ray casting**. A point that falls *inside* a solid
obstacle has distance 0, a perfect score. Overlaid on the red box, the cylinder's arc falls on the
box face or inside it, so its round shape is never penalised.

**Solution.** `laser_model_type: beam`. The beam model casts every beam on the map and compares the
expected range with the measured one, so an arc where a flat face should be, or a beam that "passes
through" an obstacle, is penalised. It is more expensive, so `max_beams` goes down to 60. Weights:
`z_hit` 0.8, `z_short` 0.05, `z_max` 0.05, `z_rand` 0.1, `sigma_hit` 0.1, `lambda_short` 0.1.

**Why.** The failure was about shape, and only a ray-casting model sees shape. With the beam model
the first 6 trials all localized and reached the goal (mean 14.7 s).

### 8. Stuck in the L-shaped pocket

**Observed.** Starting inside the pocket of the yellow L, the log printed
`Tratto N: verso -3 deg (spazio libero 1.3 m)` ("leg N: toward −3°, free space 1.3 m") every 0.1 s,
more than a thousand times, without the robot moving, until the 120 s timeout.

![The robot inside the pocket of the yellow L](images/gazebo_l_pocket.png)

![Log of the endless zero-length legs](images/log_l_pocket_loop.png)
*The same leg chosen over and over: the robot never moves, and at 119 s still 0 % of the particles agree.*

![RViz while undecided inside the L pocket](images/rviz_l_pocket.png)
*Inside the pocket: the particles (green) are split between the real position and another part of the room.*

**Why.** Two checks used **different geometry**. The direction choice looked at the minimum range in
a ±15° fan (1.3 m free), while the safety stop looked at a ±30° cone within 0.4 m, which contained
the edge of the L. Each leg ended immediately with 0 m driven, the "came from" direction did not
change, and the same direction was chosen again.

**Solution.**

* Choice and stop now use the same function, `free_along(direction)`: a corridor as wide as the robot
  (`robot_half_width` = 0.2 m). For each lidar point it computes the distance *along* the direction
  and the lateral offset, and only points inside the corridor count.
* A leg that ends after less than 0.1 m marks its direction as **blocked** (score × 0.1 within ±40°).
* After 3 blocked legs in a row the robot **reverses 0.25 m** if the space behind is free.

**Why.** The bug was an inconsistency, so the fix removes the inconsistency instead of tuning angles;
the anti-blocking rules guarantee progress in tight spaces. In all the following runs no trial got
stuck or timed out.

### 9. Phantom obstacles in the costmaps

**Observed.** After localization, Nav2 sometimes planned strange detours. In RViz the costmaps were
full of obstacles that do not exist.

![Phantom obstacles painted in the costmap](images/rviz_phantom_costmap.png)
*Costmaps after a long exploration with a wrong pose: the lidar has painted "obstacles" all over the room.*

**Why.** During exploration the pose estimate is wrong, so the costmap layers insert the lidar hits
in the wrong place.

**Solution.** `nav.clearAllCostmaps()` right before sending the goal, both in `global_localizer.py`
and in `run_trials.py`.

### 10. The benchmark crashing on a Gazebo call

**Observed.** Trial 7 of an automatic run localized in 31.8 s, then the script crashed.

**Why.** `run_trials.py` reads the ground-truth pose with the `gz model -m turtlebot3_waffle -p`
command, which occasionally answered without the pose.

**Solution.** `gz_true_pose()` retries up to 5 times with a 5 s timeout; if it still fails the trial
is recorded as a measurement error in the `note` column and the run continues. The CSV is rewritten
after every trial, so nothing is lost if the run is interrupted.

### 11. Arriving 20 cm from the goal: Nav2 goal tolerance

**Observed.** Navigations reported as "goal reached" by Nav2 but stopped 17–22 cm from the goal, i.e.
outside the 15 cm success threshold of the benchmark.

**Why.** Nav2's `general_goal_checker.xy_goal_tolerance` defaults to 0.25 m: the goal counts as
reached as soon as the robot is within 25 cm.

**Solution (not validated).** `xy_goal_tolerance: 0.10` in `not_validated/lidar_v4/amcl_global.yaml`.
The launch file had to merge parameters **recursively** (`deep_update`), otherwise the nested
`general_goal_checker` block would replace Nav2's one and lose `plugin` and `stateful`. The official
results were obtained with the default 0.25 m tolerance, which explains the failed navigations in
both result tables.

### 12. 20 cm error with a perfect yaw: AMCL lag

**Observed.** Several trials ended with 19–24 cm of position error but only 0.1–0.5° of yaw error.

**Why.** AMCL only updates after 0.1 m or 0.1 rad of motion. The robot drives at 0.22 m/s and stops
as soon as convergence is declared, so the last estimate lags a few centimetres behind along the
direction of motion, while the filter is still refining. A pure translation error with an exact yaw
is exactly the signature of this lag.

**Solution (not validated).** After convergence, stop and call AMCL's `request_nomotion_update`
service 5 times (every 0.4 s), forcing updates without motion (about 2.5 s). Implemented in
`not_validated/lidar_v4/global_localizer.py` (`refine()`) and in camera v3.

### 13. False convergence

**Observed.** In one run, starting against the north wall: after 42.8 s and 6.5 m, 77 % of the
particles were packed around a pose 2.7 m and 89° from the truth; the remaining 23 % was another,
distant hypothesis. In the official lidar run, trial 7 converged 1.5 m / 91° off.

**Why.** The 75 % criterion says how *confident* AMCL is, not whether it is *right*.

**Solution (not validated)**, `match_score()` in `lidar_v4/global_localizer.py`: at the estimated
pose, every second lidar beam is ray-cast on the map and the fraction of beams whose measured range
matches the expected one within 0.15 m is computed. Below 50 % the estimate is rejected,
`/reinitialize_global_localization` is called again and exploration continues. Ray casting is
required: just checking that points land near an obstacle would again score points inside solid
obstacles as perfect (problem 7).

Offline calibration on the map with reconstructed scans: 40 correct poses (≈ 5 cm, 3° error) score
61–100 % (median 90 %); 40 random wrong poses score at most 27 % (median 7 %); the wrong pose of the
run above scores 18 %. **Limit:** swapping two nearly identical corners still scores 83–88 %; against
that case the only protections are exploration (leaving the corner before declaring convergence)
or an extra sensor, which led to Part 2.

---

## Part 2: adding a camera and ArUco markers

### 14. Why markers, and why only in the corners

The lidar-only failures that remain are geometric: from a corner, the corners are indistinguishable.
Lorenzo decided to add **one ArUco marker per outer-wall corner, each with a different ID**, and to
leave the inner obstacles lidar-only. One marker is enough to know *which* corner the robot is in;
the lidar keeps the job of fine positioning.

![The room with the four ArUco corner panels](images/gazebo_aruco_room.png)
*`worlds/room_aruco.sdf`: the same room, walls raised to 0.8 m, one marker panel across each corner.*

Design choices (`tools/gen_room_aruco.py` generates the world and `config/aruco_markers.yaml`):

| Choice | Value | Reason |
|---|---|---|
| Dictionary | `DICT_4X4_50`, IDs 0 NE, 1 NW, 2 SW, 3 SE | four distinct IDs, large cells, easy to detect from far away |
| Placement | panel set diagonally across the corner, facing the centre | one marker per corner, visible from most of the room |
| Size | black part 0.30 m on a 0.40 m white panel | the detector needs a one-cell white margin |
| Height | panel from 0.22 to 0.62 m (marker centre 0.42 m) | entirely **above the lidar plane** (0.15 m): `room.pgm` is unchanged and the lidar-only results stay comparable |
| Collisions | none, visual only | does not disturb the robot, the lidar or the costmaps |
| Walls | raised from 0.5 to 0.8 m | backdrop for the panels; invisible to a 2D lidar |
| Drawing | black boxes on a white panel, no texture | no image files, no risk of a mirrored texture |

The world keeps the name `room`, so the benchmark script works unchanged.

### 15. The Waffle has no usable colour camera

**Found while checking.** The Waffle in `nav2_minimal_tb3_sim` (Jazzy) has only a **depth** camera
(`intel_realsense_r200_depth`, 320 × 240), and its bridge does not publish it to ROS. A depth image
cannot see a marker printed on a flat panel.

**Solution.** `urdf/waffle_camera.sdf.xacro` is a copy of the official model with one addition: an
RGB `camera` sensor (60° horizontal FOV, 5 Hz) in the position of the URDF's `camera_rgb_frame`
(0.069, −0.047, 0.117 m from `base_footprint`). `tb3_simulation_launch.py` accepts a `robot_sdf`
argument, so the installed packages are not modified. `/camera/image_raw` and `/camera/camera_info`
reach ROS through a second `parameter_bridge` (`config/aruco_camera_bridge.yaml`).

### 16. Markers missed at distance, and pose errors of metres

The node `aruco_localizer.py` detects markers with `cv2.aruco` and turns each detection into a robot
pose in the map:

```
T_map_base = T_map_marker · inv(T_cam_marker) · inv(T_base_cam)
```

with `T_cam_marker` from `cv2.solvePnPGeneric` (method `SOLVEPNP_IPPE_SQUARE`), `T_map_marker` from
`aruco_markers.yaml` and `T_base_cam` from the static TF. Before writing it into Gazebo we built an
offline test (`tools/test_aruco_offline.py`): it renders the panels seen from 1000 random robot poses
with an ideal pinhole camera, runs the real node code and compares the estimate with the true pose.

**Problems found offline and fixed:**

* **Markers not found beyond ~4 m.** At 5–6 m a marker is ~30 px wide with a white margin of only
  5 px, and the default adaptive-threshold windows were too large. Fixed with windows from 3 to 23 px
  in steps of 4, plus sub-pixel corner refinement.
* **PnP off by metres at distance.** For a small, far marker the tilt is ill-conditioned: a marker
  seen head-on or slightly from the side gives almost the same image. Fix: **planar refinement**.
  The robot is on the floor and the heights of camera and marker are known, so only (x, y, yaw) are
  unknown: 3 unknowns instead of 6, with 8 equations (4 corners × 2 coordinates). The reprojection
  error is minimised with **Levenberg–Marquardt** starting from the PnP solutions and from 5 extra
  seeds (distance from the apparent marker size, bearings −45…45° from the marker normal); the best
  solution wins. Plain Gauss–Newton sometimes diverged with the marker seen head-on.
* **Accepting a pose:** reprojection RMS below 1.5 px, marker side at least 14 px, marker within
  `max_range`, and consecutive frames consistent.

| Version (offline test) | Distance | Mean error | Max error | Max yaw error |
|---|---|---|---|---|
| solvePnP only, 640 × 480 | 4–6 m | 0.9 m | 5.7 m | 73° |
| PnP + floor constraint, 640 × 480 | 4–6 m | 1.0 m | 6.8 m | 81° |
| PnP + floor constraint, 1280 × 960 | 0–2 m | 0.03 m | 0.06 m | 1.6° |
| PnP + floor constraint, 1280 × 960 | 2–4 m | 0.10 m | 0.45 m | 6.5° |
| PnP + floor constraint, 1280 × 960 | 4–6 m | 0.28 m | 0.82 m | 8.2° |

An error below 1 m is enough to pick the right corner (the wrong hypotheses are metres away or
rotated by 90°), and the lidar does the rest.

**How the camera is used (tiebreak mode).** The node publishes every accepted pose on `/aruco/pose`.
It publishes `/initialpose` (re-seeding AMCL around the camera pose, with
σ = 0.05 + 0.06 · distance m) only if AMCL has not converged yet (σ > 0.5 m), or if AMCL has converged
but disagrees with the camera by more than 1.5 m or 60° (wrong corner). If AMCL agrees, the camera
does nothing: precision stays with the lidar. With `aruco_mode:=monitor` it never corrects AMCL.

### 17. Too slow at 1280 × 960

**Observed** (first Gazebo run): the camera dropped from 5 to about **1.8 images/s** on the laptop
(no dedicated GPU), and no marker was ever confirmed.

**Solution.** 960 × 720 (45 % fewer pixels) with `max_range` 4.5 m; offline the maximum error at that
range stays at 0.56 m, and the camera runs at about 2–3 images/s. A diagnostic line every 5 s
(images received, markers seen, rejection reasons) and a snapshot of the camera view in
`/tmp/aruco_debug.png` were added to make such problems visible. The 1280 × 960 version is kept in
`history/`.

### 18. Every detection rejected while rotating

**Observed.** In the same run, markers were detected but every pose was rejected.

**Why (bug).** To confirm a pose the node required 3 consecutive frames with the same position **and
yaw**. While the robot rotates the yaw really changes between frames (at 2 images/s and 0.5 rad/s,
about 15°), so every estimate was discarded.

**Solution.** `consistent()` compares only the **position** (tolerance 0.15 + 0.06 · distance m), and
2 frames are enough.

### 19. The camera sees only 60°: the reconnaissance turn

**Lorenzo's idea.** The lidar sees 360°, the camera only 60° ahead: without a dedicated motion a
marker may never be framed. The robot should first make a slow full turn on the spot.

**Implementation** (`camera_localizer.py`, which *extends* `GlobalLocalizer` without modifying it):
after the global re-initialization the robot turns at `look_speed` = 0.3 rad/s (≈ 17°/s, one turn in
about 21 s). At about 2 images/s a marker stays in view for 4–5 images, and 2 are needed. Once the
camera has published `/initialpose`, the robot keeps turning until the lidar gathers 75 % of the
particles, **without** the 1 m travel requirement (the marker has already removed the corner
ambiguity). If the turn ends without localization, the robot switches to the lidar exploration legs
without re-initializing AMCL; `aruco_localizer` keeps correcting if a marker shows up meanwhile.

![RViz during a camera_localizer run](images/rviz_camera_localizer.png)
*A camera_localizer run: marker 1 seen at 4.4 m, camera pose consistent with AMCL (0.34 m apart).*

First successful run: marker 2 seen at 2.8 m after 3.4 s, **localized in 7.5 s with 0 m driven**,
goal reached in 9.8 s.

### 20. Stale camera poses and the corner blind spot

Two issues showed up in the 10-trial camera runs (details in [results.md](results.md)):

* **Stale camera pose.** In the benchmark the robot is teleported between trials. A camera pose
  published *before* the re-initialization was sometimes counted as valid, and convergence was
  accepted without the 1 m of driving even though the lidar had found it alone (trial 10 of the first
  run, trials 5 and 10 of the official one; all results were nevertheless correct).
  *Fix developed, not validated* (`not_validated/camera_v3/`): remember the time of the
  re-initialization and ignore camera poses older than that; plus the stationary refinement of problem 12.
* **Corner blind spot** (trial 7 of the official run, start at (−2.58, 2.58), the NW corner). No marker
  was seen: the NW marker was about 0.4 m away, and with the camera 0.12 m above the floor and a 47°
  vertical FOV the panel (up to 0.57 m high) only fits in the image from about 1.1 m; markers NE and SW
  were about 5.4 m away, beyond the 4.5 m limit of the 960 × 720 version (SE 7.7 m). The robot fell back
  to the lidar, which after 1 m chose the opposite corner (5.4 m, 180°).
  *Fix developed, not validated* (`not_validated/camera_v4/`): after a lidar-only convergence,
  a **verification turn**; the estimate is accepted only if the camera confirms it, otherwise
  `aruco_localizer` corrects AMCL and exploration resumes. Other options, not implemented: markers
  also in the middle of the walls, a higher or upward-tilted camera, or a higher resolution
  (1280 × 960 reaches 6 m but runs at ~1.8 fps on this laptop).

---

## Practical issues along the way

| Problem | Cause | Fix |
|---|---|---|
| Nav2 goal rejected, "Navigation: inactive", `controller_server` and `map_server` failed to change state | duplicated nodes: an earlier simulation was still running in the background | `pkill -f "gz sim"; pkill -f ros2`, `ros2 daemon stop`, check with `ros2 node list`, then relaunch |
| `StopIteration` when starting the node | version `0.0.1` in `setup.py` different from `0.0.0` in `package.xml`, stale metadata in `build/` | align versions, `rm -rf build/robot_localizer install/robot_localizer`, rebuild |
| Updated files apparently not used | the downloaded copy had a different name (e.g. `global_localizer (1).py`) | check the installed file with `grep` before every benchmark |
| Lidar scan rotated with respect to the map in RViz | "2D Pose Estimate" given with a wrong heading | the project no longer needs a manual initial pose |
| `gz: command not found` after installing | environment not reloaded | `source ~/.bashrc` |
