# Earlier versions (history)

Kept to document the evolution of the project in the report. Not installed; code comments and log messages are in Italian, as originally written.

| File | Stage | Why it was replaced |
|---|---|---|
| `global_localizer_v1_cross.py` | "cross" exploration (Lorenzo's first strategy) | from corners half of the arms hit the walls and the robot kept seeing the same ambiguous corner |
| `global_localizer_v2_legs.py` | first version of the legs toward open space | endless zero-length legs in the L pocket (choice and stop used different geometry); no costmap clearing |
| `amcl_global_v1_particles_recovery.yaml` | more particles, recovery, faster updates, 120 beams, default likelihood model | corner ambiguity, slow rejection of wrong hypotheses |
| `amcl_global_v2_strict_likelihood.yaml` | stricter likelihood field (z_hit 0.8, z_rand 0.2, sigma_hit 0.1, 180 beams) | cylinder confused with a box corner: the likelihood field ignores shape → beam model |
| `aruco_localizer_v1_1280.py`, `waffle_camera_1280.sdf.xacro` | camera at 1280 × 960, 3 frames with equal position and yaw | 1.8 fps on the laptop; yaw check rejected every detection during rotation |
| `camera_localizer_v1_turn.py` | first reconnaissance turn | did not reset the camera fix between benchmark trials |
