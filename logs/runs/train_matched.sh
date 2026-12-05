#!/bin/bash
# torque_matched_seed0 (2026-11-17): Mecanum-Tracking-Torque-Matched-v0 = -Turn-v0 with the local weight ratios of the
# NMPC's cost (heading, velocity, yaw rate, torque relative to position as the NMPC's tuned Q / R; bounded kernels for
# heading, yaw rate and torque). Everything else as torque_turn_seed0 (train_turn.sh): seed 0, 2048 envs, early stop
# after 100 iterations without improvement (at least 200). Logged locally (tensorboard), not to W&B.
# Start detached: setsid nohup bash logs/runs/train_matched.sh > logs/runs/train_matched.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
LOG=logs/runs/torque_matched_seed0.log
gpu_free() { nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1; }
while [ "$(gpu_free)" -lt 9000 ]; do sleep 60; done
echo "[train] $(date +%H:%M) start, $(gpu_free) MiB free"
$PY -u scripts/rsl_rl/train.py --task Mecanum-Tracking-Torque-Matched-v0 --headless --seed 0 --num_envs 2048 \
    --run_name torque_matched_seed0 --early_stop_patience 100 --early_stop_min_iters 200 > $LOG 2>&1 &
P=$!
while kill -0 $P 2> /dev/null; do
    if grep -qE "Error executing job|OutOfMemoryError|Traceback" $LOG; then sleep 60; kill -9 $P 2> /dev/null; fi
    if grep -q "Training time" $LOG; then sleep 300; kill -9 $P 2> /dev/null; fi  # Isaac sometimes hangs on exit
    sleep 30
done
grep -q "Training time" $LOG || { echo "[train] FAILED, see $LOG"; exit 1; }
echo "[train] $(date +%H:%M) done: $(ls -v logs/rsl_rl/mecanum_tracking_torque/*_torque_matched_seed0/model_*.pt | tail -1)"
