# Results

## Method

The benchmark scripts (`run_trials` for Version A, `run_trials_camera` for Version B) run N trials in
the same simulation. In each trial they:

1. teleport the robot to a random free pose (at least 0.35 m from walls and obstacles, random
   heading) with Gazebo's `set_pose` service;
2. run global localization (`GlobalLocalizer` or `CameraLocalizer`, the same code as the nodes);
3. measure the error between the AMCL estimate and the **ground truth** read from Gazebo;
4. send a random free goal at least 1.5 m away and record navigation time, final error with respect
   to the ground truth, and the minimum lidar distance from obstacles (below 0.17 m = possible contact);
5. append a row to `~/ros2_ws/trials_YYYYMMDD_HHMM.csv`.

Success criteria: **localization** = error ≤ 15 cm; **navigation** = goal reached, final error ≤ 15 cm,
no possible contact. Times include everything from the global re-initialization (for Version B also
the reconnaissance turn).

Both versions use the same AMCL configuration (`config/amcl_global.yaml`: 8000/1000 particles,
recovery 0.001/0.1, updates every 0.1 m / 0.1 rad, beam model with 60 beams) and Nav2's default
parameters (`xy_goal_tolerance` 0.25 m).

The CSV files in [`../results/`](../results/) were rebuilt from the terminal output of the benchmark
(the script prints every CSV row); values are identical.

## Summary

| Metric | A: lidar only (1849) | B: lidar + camera, official (2000) | B: lidar + camera, first run (1949) |
|---|---|---|---|
| Localized within 15 cm | 9/10 | 7/10 | 7/10 |
| Mean / max time (correct trials) | 14.6 s / 23.4 s | 10.6 s / 30.2 s | 10.3 s / 19.5 s |
| Mean error (correct trials) | 8.0 cm | 3.8 cm | 4.8 cm |
| Wrong convergences (> 0.5 m) | 1 (1.54 m) | 1 (5.4 m) | 0 |
| Max position error | 1.54 m | 5.4 m | 0.23 m |
| Navigation success | 7/10 | 8/10 | 8/10 |
| Possible contacts | 0 | 0 | 0 |

Version B splits into two groups:

| Group (official run 2000) | Trials | Position error | Time | Driven |
|---|---|---|---|---|
| Marker seen during the turn | 1, 3, 4, 5, 9, 10 | 1.9–7.1 cm | 3.0–11.6 s (mean 7.4 s) | 0 m |
| No marker, lidar exploration | 2, 6, 7, 8 | 1 cm, 18 cm, 20 cm and 5.4 m (trial 7) | 27–31 s | ≈ 1 m |

Over both camera runs, every trial in which a marker was seen localized correctly: **13/13, maximum
error 7.1 cm, without moving**.

## Version A: lidar only, official run `trials_20261218_1849.csv`

| Trial | Start (x, y) [m] | Loc. time [s] | Position error [m] | Yaw error [°] | Driven [m] | Nav. time [s] | Arrival error [m] | Min. obstacle distance [m] |
|---|---|---|---|---|---|---|---|---|
| 1 | −1.57, −0.17 | 15.5 | 0.080 | 0.2 | 2.9 | 13.0 | 0.032 | 0.904 |
| 2 | 0.12, −1.02 | 23.4 | 0.018 | 5.6 | 3.1 | 12.0 | 0.220 | 0.713 |
| 3 | 1.98, 0.92 | 13.2 | 0.082 | 0.6 | 2.4 | 13.4 | 0.049 | 0.485 |
| 4 | 2.58, 1.17 | 16.6 | 0.083 | 0.3 | 3.0 | 7.7 | 0.073 | 0.776 |
| 5 | −0.52, 1.53 | 10.5 | 0.129 | 0.3 | 1.0 | 9.6 | 0.029 | 0.836 |
| 6 | −2.58, 0.33 | 21.4 | 0.024 | 6.3 | 3.0 | 18.5 | 0.085 | 0.387 |
| 7 | 0.08, −2.02 | 23.4 | **1.542** | **91.0** | 3.3 | 14.2 | **3.933** | 0.485 |
| 8 | 2.03, 0.53 | 8.2 | 0.108 | 0.0 | 1.2 | 7.5 | 0.053 | 0.584 |
| 9 | 1.78, −0.02 | 10.6 | 0.110 | 0.4 | 1.0 | 13.7 | 0.017 | 0.304 |
| 10 | −2.42, 2.08 | 12.4 | 0.086 | 0.3 | 1.6 | 18.2 | 0.177 | 0.502 |

* Trial 7 is a false convergence (1.54 m, 91°): Nav2 reached the goal *in the estimated frame*, so the
  robot stopped 3.9 m from the real goal (problem 13 in [problems_and_solutions.md](problems_and_solutions.md)).
* Trials 2 and 10 stopped 22 and 18 cm from the goal because of Nav2's 0.25 m goal tolerance (problem 11).
* Driving is needed every time: 1.0–3.3 m, because the 1 m minimum travel prevents trusting a single
  ambiguous view.

## Version B: lidar + camera, official run `trials_20261218_2000.csv`

| Trial | Start (x, y) [m] | Marker seen | Loc. time [s] | Position error [m] | Yaw error [°] | Driven [m] | Nav. time [s] | Arrival error [m] | Min. obstacle distance [m] |
|---|---|---|---|---|---|---|---|---|---|
| 1 | −0.67, 2.03 | yes | 6.7 | 0.054 | 4.2 | 0 | 15.9 | 0.050 | 0.394 |
| 2 | −1.57, −2.58 | no | 31.2 | 0.178 | 0.8 | 1.0 | 27.2 | 0.074 | 0.208 |
| 3 | 2.08, 0.12 | yes | 8.9 | 0.029 | 7.3 | 0 | 11.1 | 0.237 | 0.826 |
| 4 | −2.47, 1.33 | yes | 9.9 | 0.050 | 5.7 | 0 | 10.3 | 0.064 | 0.429 |
| 5 | 0.33, 1.62 | yes | 4.1 | 0.019 | 7.1 | 0 | 11.4 | 0.006 | 0.626 |
| 6 | 1.78, −2.62 | no | 29.1 | 0.196 | 0.4 | 1.2 | 14.8 | 0.207 | 0.307 |
| 7 | −2.58, 2.58 | no | 26.9 | **5.400** | **179.5** | 1.0 | 37.6 | 0.030 * | 0.376 |
| 8 | 0.08, 0.33 | no | 30.2 | 0.010 | 0.4 | 1.0 | 8.2 | 0.138 | 0.605 |
| 9 | −0.38, 2.38 | yes | 11.6 | 0.033 | 6.9 | 0 | 12.1 | 0.053 | 0.554 |
| 10 | −0.57, −2.08 | yes | 3.0 | 0.071 | 4.2 | 0 | 14.4 | 0.045 | 0.487 |

\* In trial 7 the robot still ended 3 cm from the goal. The most likely explanation (not verified in
the logs) is that during the 37.6 s of navigation the lidar, now seeing the room from other points,
let AMCL's recovery mechanism jump to the true pose.

* **Trial 7** (start in the NW corner): no marker in view (own marker too close for the vertical FOV,
  the others farther than 4.5 m), lidar fallback, opposite corner (problem 20).
* **Trials 2, 6, 8**: no marker during the turn; after the 21 s turn the lidar legs take ~1 m and the
  usual ~20 cm AMCL lag appears in trials 2 and 6 (problem 12). The total time (27–31 s) includes the turn.
* **Yaw error 4–7°** in the marker trials: the estimate is read right after the turn at 17°/s and AMCL
  is about 0.4 s behind the rotation. After straight legs the yaw is nearly exact.
* **Trials 5 and 10**: the camera published a pose before the re-initialization, and it was counted
  (problem 20). Both results were correct.
* The two failed navigations (trials 3 and 6, 24 and 21 cm) are again Nav2's 0.25 m goal tolerance.

## Version B, first run `trials_20261218_1949.csv`

Same code as the official run. 7/10 localized within 15 cm (all 7 marker trials 3.5–6.5 cm, 0 m
driven, mean 10.3 s), **no wrong convergence** (maximum error 0.23 m), navigation 8/10. Trials 2, 4 and
6 saw no marker (all starts in the west half, near the blue bar or the cylinder, probably hiding the
markers or out of range) and fell back to the lidar with 17–23 cm of lag error. Full table in the CSV.

## Interpretation

* **Version A** is the more *robust* in success rate (9/10) because it always drives until the view
  is unambiguous, but it is slower, always needs 1–3 m of motion and can still converge on a wrong pose
  (1 case in 10).
* **Version B** is **faster and far more precise whenever a marker is seen** (no motion at all,
  error a few centimetres), and the camera never gave a wrong pose. Its weak point is not the camera
  but the case in which *no* marker is visible: then it is Version A plus a 21 s turn. The two
  improvements prepared but not validated (camera v3/v4, see [`../not_validated/`](../not_validated/README.md))
  target exactly those cases.
