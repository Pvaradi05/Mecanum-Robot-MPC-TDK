# Handoff 5: pictures for the thesis

Branch `thesis-experiments`. All outputs are in `results/thesis/07_figures/`; raw renders and logs in
`logs/eval/thesis_figures/` (outside git). Every command below is run from the repository root after `source env.sh`
(`$PY` = the Isaac Lab Python, `$KIT_PORTABLE` = this account's Kit root, D33). Decisions: D51–D56 in
`results/thesis/DECISIONS.md`. This report is assembled by `experiments/thesis/t7_report.py` from this text and the
generated tables.

## Overview

| thesis figure | files | method | script |
|---|---|---|---|
| Fig. 3-2 (Task A) | `scene_many_t03.0s.png`, `scene_many_t06.0s.png`, `scene_many_t09.0s.png`, `scene_few_t02.5s.png`, `scene_few_t05.5s.png`, `scene_few_t08.5s.png` | Isaac Lab training scene, RTX real-time renderer, TDK policy | `scripts/rsl_rl/render_training_scene.py` (the TDK's script, new options with unchanged defaults, D51) |
| Fig. 3-3 (Task B) | `wheel_geometry.json`, `wheel_rollers.csv`, `wheel_spheres.csv`, `wheel_check.md`; `wheel_front.png`, `wheel_oblique.png`, `roller_spheres.png`, `wheel_all_spheres.png` | B1: URDF parsed with numpy; B2: Isaac Sim RTX path tracing of the URDF geometry | `experiments/thesis/t7_b1_wheel_geometry.py`, `scripts/tools/render_urdf_geometry.py` (new) |
| Fig. 3-5 (Task C) | `fig_example_paths.csv`, `example_paths_table.csv`, `example_paths_candidates.csv`, `example_paths_setcheck.md`, `example_paths_preview.{png,pdf}` | reference tables measured with numpy; preview with the TDK's plot script | `experiments/thesis/t7_c_example_paths.py`, `scripts/tools/plot_training_paths.py` (the TDK's script, unchanged) |
| Annex B.2 (Task D) | `robot_persp.png`, `robot_top.png`, `robot_side.png` | Isaac Sim RTX path tracing of the URDF visual meshes | `scripts/tools/render_urdf_geometry.py` (new) |
| Appendix A.3 (Task E) | `thesis_media/videos/accuracy_circle_s100_nmpc_ofnmpc.mp4`, `thesis_media/videos/demo_recovery_ofnmpc_100cm_135deg.mp4` | the TDK's video protocol and compose tools | `scripts/rsl_rl/play_shapes.py` (+ `--controller ofnmpc`, D51), `scripts/tools/compose_accuracy_video.py`, `compose_demo_recovery.py` |

Every picture shows the comparison plant, `MECANUM_CFG` with `assets/robots/own_mecanum/robot_measured.urdf` (Task A:
printed by each run, see the table; Tasks B and D: the renderer reads that file only). No picture contains text, axis
labels, UI elements or gizmos; every render is 3200 px wide (the Task C preview, drawn by the TDK plot script with its titles and axes, is a preview only).

## Task B1: Sec. 3.3 checked against `robot_measured.urdf`

    $PY experiments/thesis/t7_b1_wheel_geometry.py

{{INCLUDE wheel_check.md}}

**Result: every claim of Sec. 3.3 agrees with the URDF.** No difference was found.

## Task A: Isaac Lab scene (Fig. 3-2)

Commands (`logs/runs/figures_thesis_scene.sh`; one Isaac process per variant, the instants in one run):

    CKPT=logs/rsl_rl/mecanum_tracking_torque/2026-10-31_14-06-12_torque_turn_seed0/model_325.pt
    $PY scripts/rsl_rl/render_training_scene.py --task Mecanum-Tracking-Torque-Turn-v0 --checkpoint $CKPT \
        --out_dir logs/eval/thesis_figures/scene_many --prefix scene_many --settle_renders 30 --headless \
        --enable_cameras --kit_args "$KIT_PORTABLE" --num_envs 100 --spacing 1.5 --seed 11 --cam_azim 45 \
        --cam_elev 38 --cam_dist 19.5 --lookat_dy 2.5 --width 3200 --height 2000 --times 3.0 6.0 9.0
    $PY scripts/rsl_rl/render_training_scene.py --task Mecanum-Tracking-Torque-Turn-v0 --checkpoint $CKPT \
        --out_dir logs/eval/thesis_figures/scene_few --prefix scene_few --settle_renders 30 --headless \
        --enable_cameras --kit_args "$KIT_PORTABLE" --num_envs 9 --spacing 1.3 --seed 11 --cam_azim 60 \
        --cam_elev 40 --cam_dist 5.4 --lookat_dy 0.8 --width 3200 --height 2000 --times 2.5 5.5 8.5

The camera looks at the centre of the env grid, moved `--lookat_dy` towards the camera; the eye is `--cam_dist` from
that point at the given azimuth (0 = from −y, 45 = from the −x/−y corner) and elevation. Values printed by the runs:

{{SCENE_CAMERAS}}

**Training randomisation: on.** The scene is the training task `Mecanum-Tracking-Torque-Turn-v0` as built by the
script: friction randomised per body at startup (static 0.5–1.1, dynamic 0.4–1.0), base mass scaled by 0.8–1.2 at
startup, random start pose (±0.3 m, any yaw) and random start point on a random training path, random initial errors
(with probability 0.5 a position offset up to 0.4 m, with probability 0.5 a heading offset up to ±180°), observation
noise on. The script switches off only the speed curriculum (time scale 1), as for the TDK picture. Each robot follows
its own training path; the next 10 s of it is painted on the ground (green), with the current reference point (red) and
the look-ahead (blue), as in the TDK picture.

**TDK picture vs new (the TDK file is linked, not copied):**

| TDK: `thesis_media/figures/training_scene.png` | new, many robots: `scene_many_t06.0s.png` | new, few robots: `scene_few_t05.5s.png` |
|---|---|---|
| ![TDK](../../../thesis_media/figures/training_scene.png) | ![many](scene_many_t06.0s.png) | ![few](scene_few_t05.5s.png) |

| | TDK picture | new, many | new, few |
|---|---|---|---|
| robots | 25 (5 × 5) | 100 (10 × 10) | 9 (3 × 3) |
| spacing | not recorded (script default 2.2 m) | 1.5 m | 1.3 m |
| seed | 3 | 11 | 11 |
| camera | from the front (−y), 50° elevation | from the −x/−y corner (azimuth 45°), 38° | azimuth 60°, 40°, 5.4 m away |
| resolution | 2400 × 1500 px | 3200 × 2000 px | 3200 × 2000 px |
| instants | one picture | 3.0, 6.0, 9.0 s | 2.5, 5.5, 8.5 s |
| other | — | — | frame 6.2 m wide at the look-at point: a 0.27 m robot there is ≈ 140 px long, nearer ones larger |

## Task B2: renders of the roller-level wheel model (Fig. 3-3) and Task D: the robot (Annex B.2)

Command (`logs/runs/figures_thesis_geometry.sh`; `robot_persp` re-rendered with the camera moved back, D55):

    $PY scripts/tools/render_urdf_geometry.py --out_dir logs/eval/thesis_figures/geometry --width 3200 --spp 256 \
        --headless --enable_cameras --kit_args "$KIT_PORTABLE"
    $PY scripts/tools/render_urdf_geometry.py --out_dir logs/eval/thesis_figures/geometry --views robot_persp \
        --width 3200 --spp 256 --headless --enable_cameras --kit_args "$KIT_PORTABLE"

Method (D53): Isaac Sim 5.1, RTX path tracing. The script parses `robot_measured.urdf` and builds a USD stage from
it: the visual meshes (`meshes/chassis_visual.stl`, `meshes/roller.stl`), the hub's visual cylinder (r = 21.0 mm,
width 33.6 mm, written as a 256-sided mesh) and the 6 collision spheres per roller (icosphere meshes of the URDF
radii), each placed with the URDF's joint and element poses (all joints at 0). Nothing is redrawn by hand; no robot
file is changed. The colours are the URDF's `<material>` colours, the same in every view. Lighting: an even dome light
plus a broad distant light (25° angular size, soft shadows). The ground is a light-grey slab whose top is z = 0, the
plane the wheels stand on.

- `wheel_front.png`: the front_left wheel seen along its axle from outside, orthographic. Roller 00 is lowest; its
  middle spheres touch z = 0; the hub (r = 21.0 mm) is 9.28 mm above the ground.
- `wheel_oblique.png`: the same wheel, camera at 30° to the axle and 10° above the ground, orthographic: the rollers'
  45° inclination is visible.
- `roller_spheres.png`: roller 00 alone, side view perpendicular to its axis, orthographic. The six spheres are drawn
  solid; the roller mesh is a 30 % tint over them with its silhouette as a 0.15 mm line (two renders with the same
  camera, composited, D53). The spheres' outer points lie on the barrel outline; the end spheres reach 5.04 mm past the
  roller's ends (wheel_check.md).
- `wheel_all_spheres.png` (optional (c)): the wheel as in `wheel_oblique`, rollers see-through (opacity 0.3), all 54
  spheres solid.
- `robot_persp.png`, `robot_top.png`, `robot_side.png`: the robot alone on the ground (front-left, perspective; top and
  right side, orthographic).

Camera parameters (from `render_cameras.json`, which the script writes):

{{RENDER_CAMERAS}}

## Task C: example paths (Fig. 3-5)

    $PY experiments/thesis/t7_c_example_paths.py
    $PY scripts/tools/plot_training_paths.py --out results/thesis/07_figures/example_paths_preview \
        --paths smooth=train_own/train_088_fixed tight=train_own_sharp/sharp_038_tight_fixed \
        polygon=train_own_sharp/sharp_172_polygon_fixed

Chosen paths (rule in D54; all candidates with their measures in `example_paths_candidates.csv`):

- **smooth: `refs/train_own/train_088_fixed`**: of the smooth paths no longer than the median (19.0 m), the one whose
  tightest bend is closest to the 0.2 m limit (0.223 m), so the bend is visible.
- **tight: `refs/train_own_sharp/sharp_038_tight_fixed`**: the tight path with the most separate turns tighter than
  0.1 m (5), tightest 0.030 m.
- **polygon: `refs/train_own_sharp/sharp_172_polygon_fixed`**: the polygon with the largest turning angle (159.5°, at
  one of its 6 corners).

All three are fixed-heading tables, as in the TDK figure. Measures: length = sum of sample distances; duration = t of
the last sample; tightest turn radius = minimum 3-point circumradius at ±5 mm arc length; polygon turning angle =
the change of the direction of travel summed over one corner.

{{PATHS_TABLE}}

**Each chosen path is within its limit in the text.** The whole training sets (fixed-heading paths) are within the
limits too:

{{INCLUDE example_paths_setcheck.md}}

`fig_example_paths.csv` columns: `kind`, `file`, `t_s` [s], `x_m`, `y_m` [m] (the table's X, Y: every path starts at
the origin), `is_start` (1 on the first sample), `dir_x`, `dir_y` (unit direction of travel, towards the next sample).

**TDK figure vs new preview (the TDK file is linked, not copied):**

| TDK: `thesis_media/figures/training_paths.png` | new: `example_paths_preview.png` |
|---|---|
| ![TDK](../../../thesis_media/figures/training_paths.png) | ![new](example_paths_preview.png) |

| kind | TDK figure | new |
|---|---|---|
| smooth | `train_000_fixed`: 14.9 m, 149 s | `train_088_fixed`: 17.9 m, 179 s |
| tight | `sharp_018_tight_fixed`: 5.5 m, 55 s | `sharp_038_tight_fixed`: 6.0 m, 60 s |
| polygon | `sharp_008_polygon_fixed`: 3.7 m, 37 s | `sharp_172_polygon_fixed`: 4.0 m, 40 s |

(TDK values: the titles of the TDK figure.)

## Task E: videos of the new experiments (Appendix A.3)

    bash logs/runs/video_thesis_ofnmpc.sh

Following `logs/runs/video_accuracy.sh` and `video_demo_recovery.sh` (same `play_shapes.py` protocol, camera
settings and compose tools). OF-NMPC = `--controller ofnmpc --of_lambda 0.02` with the NMPC's weights; `--obs_noise`
in both. Recorded alone on the machine, one run at a time (D56).

1. NMPC (left) and OF-NMPC (right) side by side on the circle at 0.10 m/s (`logs/eval/final_accuracy/refs_s100/
   shapes_circle`, the accuracy evaluation's reference), starting on the path, fixed heading, the driven path drawn
   over the reference, below each a true-scale zoom around the reference point with the lag / cross-track split, at
   the bottom the position error over time.
2. The OF-NMPC from 100 cm sideways and 135° on the circle (`logs/eval/final_recovery/refs/circle`, the handoff-4
   Step 2 case), lost above 2 m, shown until 1.2 s after settling.

{{VIDEOS}}

The runs are the evaluation's runs: the logs of the three recordings are bit-identical to the handoff-4 logs of the
same cases (`logs/eval/thesis_accuracy/{nmpc,ofnmpc}_s100/shapes_circle.csv`,
`logs/eval/thesis_recovery/ofnmpc_y100_psi135/circle.csv`; x, y, torques and d̂ over all rows). The recovery overlay
marks settling by the compose tool's own rule (1 cm and 5° held for 2 s, from the clip's log): 13.55 s. The MP4s are
small (table) and committed like the TDK's videos; the raw frames and logs are in `logs/videos/raw/thesis_*`. The
overlay texts are in Hungarian, as in the existing `thesis_media/videos/`.

## Deviations from the handoff

- **Script changes** (all allowed by §2.1, none to controllers, plant, env, policy or model; D51):
  `render_training_scene.py` got `--cam_azim`, `--prefix`, `--settle_renders` (defaults reproduce the old behaviour);
  `play_shapes.py` got `--controller ofnmpc` (the handoff's Task E needs it; it had no OF-NMPC option);
  the two compose tools got an OF-NMPC colour.
- **Task A ground:** the training scene's own ground (Isaac Lab's default blue grid material) is kept, as in the TDK
  picture. It is part of the scene, not a viewport grid helper; replacing it would change the env's look (D52).
- **Task B2 method:** Isaac Sim rendering, but from a USD stage built by the script from the parsed URDF rather than
  through the URDF importer (D53), so that single wheels, single rollers and visual-only spheres can be shown.
- **`roller_spheres.png`** is a composite of two renders with the same camera (spheres; roller mesh), because RTX's
  transparency did not show the spheres inside the roller clearly (D53).
- **Views looking down at the ground** (`wheel_oblique`, `wheel_all_spheres`, `robot_persp`, `robot_top`) have the
  light-grey ground as background; the horizontal views (`wheel_front`, `robot_side`, `roller_spheres`) have white.
- **Task E** overlays are in Hungarian (the TDK tools' labels). The MP4s are committed (5.9 and 1.6 MB, not "large"
  in the sense of §2.6; the TDK's videos are in git too).

## Files in `results/thesis/07_figures/`

{{FILES}}
