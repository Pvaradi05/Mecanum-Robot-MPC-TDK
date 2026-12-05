#!/bin/bash
# Video of the real-robot task's first policy (twist_pi_seed0, Mecanum-Tracking-TwistPI-v0, 2026-11-26): one lap of the
# circle of refs/test_shapes (0.75 m radius, 0.1 m/s, fixed heading, 49 s), from its start, with the observation noise,
# 2x fast-forward -> logs/videos/twist_pi_seed0_circle.mp4
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
CKPT=$(ls -v logs/rsl_rl/mecanum_tracking_twist_pi/*_twist_pi_seed0/model_*.pt | tail -1)
mkdir -p logs/videos
$PY -u scripts/rsl_rl/play_shapes.py --task Mecanum-Tracking-TwistPI-Eval-v0 --checkpoint $CKPT \
    --traj_dir $R/test_shapes --shapes circle --obs_noise --duration 25 \
    --width 1280 --height 720 --cam_elev 60 --marker_scale 0.35 --line_radius 0.008 \
    --out logs/videos/twist_pi_seed0_circle.mp4 --headless --enable_cameras > logs/videos/twist_pi_seed0_circle.log 2>&1
grep -E "\[shapes\]|Traceback|PhysX error|out of memory" logs/videos/twist_pi_seed0_circle.log
