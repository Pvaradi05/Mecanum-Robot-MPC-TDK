#!/bin/bash
# Presentation demo videos (2026-11-16).
# 1. The NMPC (its Bryson-index BO weights, as in the final evaluations, with the observation noise) writes MOGI in
#    joined handwriting (tools/gen_text_reference.py: 17.3 m, 0.12 m/s, 148 s), filmed from straight above on the plain
#    blue ground, the driven path drawn in red; 5x fast-forward -> thesis_media/videos/demo_mogi_nmpc.mp4
# 2. Parallel training: 100 envs of the training task (Torque-Turn-v0) 1.5 m apart, black robots, actions sampled as
#    PPO samples them, the policy of torque_turn_seed0 swapped for later checkpoints (iterations 0, 100, 200, 325),
#    the camera pulling back from a few robots to the crowd; 1.5x -> thesis_media/videos/demo_training.mp4
# Start detached: setsid nohup bash logs/runs/video_demo.sh > logs/runs/video_demo.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
V=logs/videos/demo
mkdir -p $V

$PY scripts/tools/gen_text_reference.py --out $V/mogi_ref --plot $V/mogi_ref.png
NMPC_W=$(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md)
$PY scripts/rsl_rl/demo_writing.py --controller nmpc $NMPC_W --obs_noise --traj $V/mogi_ref/mogi.csv \
    --out $V/demo_mogi_nmpc.mp4 --headless --enable_cameras > $V/demo_mogi_nmpc.log 2>&1
cp $V/demo_mogi_nmpc.mp4 thesis_media/videos/

D=logs/rsl_rl/mecanum_tracking_torque/2026-10-31_14-06-12_torque_turn_seed0
$PY scripts/rsl_rl/demo_training.py \
    --stages 0:$D/model_0.pt 7:$D/model_100.pt 13:$D/model_200.pt 19:$D/model_325.pt --duration 30 \
    --cam_start 4.6 36 -20 --cam_move 2 24 --out $V/demo_training.mp4 --headless --enable_cameras \
    > $V/demo_training.log 2>&1
cp $V/demo_training.mp4 thesis_media/videos/
echo "[demo] DONE $(date +%H:%M)"
