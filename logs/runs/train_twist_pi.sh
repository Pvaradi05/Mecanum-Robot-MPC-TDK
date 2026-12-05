#!/bin/bash
# twist_pi_seed0 (2026-11-25): Mecanum-Tracking-TwistPI-v0, the real-robot task = -Turn-v0 with a base twist
# (<= 0.18 m/s) -> mecanum IK -> the XM430s' own velocity PI (XM430VelocityPI), the 139 g battery, no 7 mm position
# kernel, torque (-4 mean tau^2) and action-rate (-0.25) penalties, the last action observed. Open points:
# docs/twistpi_otletek.md. Same protocol as train_matched.sh: seed 0, 2048 envs, early stop after 100 iterations
# without improvement (at least 200). Logged locally (tensorboard), not to W&B.
# Start detached: setsid nohup bash logs/runs/train_twist_pi.sh > logs/runs/train_twist_pi.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
LOG=logs/runs/twist_pi_seed0.log
gpu_free() { nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1; }
while [ "$(gpu_free)" -lt 9000 ]; do sleep 60; done
echo "[train] $(date +%H:%M) start, $(gpu_free) MiB free"
$PY -u scripts/rsl_rl/train.py --task Mecanum-Tracking-TwistPI-v0 --headless --seed 0 --num_envs 2048 \
    --run_name twist_pi_seed0 --early_stop_patience 100 --early_stop_min_iters 200 > $LOG 2>&1 &
P=$!
while kill -0 $P 2> /dev/null; do
    if grep -qE "Error executing job|OutOfMemoryError|Traceback" $LOG; then sleep 60; kill -9 $P 2> /dev/null; fi
    if grep -q "Training time" $LOG; then sleep 300; kill -9 $P 2> /dev/null; fi  # Isaac sometimes hangs on exit
    sleep 30
done
grep -q "Training time" $LOG || { echo "[train] FAILED, see $LOG"; exit 1; }
echo "[train] $(date +%H:%M) done: $(ls -v logs/rsl_rl/mecanum_tracking_twist_pi/*_twist_pi_seed0/model_*.pt | tail -1)"
