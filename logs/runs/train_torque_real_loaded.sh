#!/bin/bash
# torque_real_loaded_seed0 (2026-12-03): Mecanum-Tracking-TorqueRealLoaded-v0 = -TorqueReal-v0 with the four steel
# weights on the chassis edges (4.886 kg, robot_measured_weights.urdf: heavy pair on the floor, light pair at mid-height) and a +-2 cm CoM randomization. -TorqueReal-v0 = the real-robot torque task = -Turn-v0 (wheel torques
# at 20 Hz) without the 7 mm position kernel (so the -4 torque term weighs ~50x more against position, as in
# -TwistPI-v0), + a torque-rate penalty (-20 ||du||^2) with the last torque observed, and the 139 g battery.
# Same protocol as train_twist_pi.sh: seed 0, 2048 envs, early stop after 100 iterations without improvement (at
# least 200). Logged locally (tensorboard), not to W&B.
# Start detached: setsid nohup bash logs/runs/train_torque_real_loaded.sh > logs/runs/train_torque_real_loaded.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
LOG=logs/runs/torque_real_loaded_seed0.log
gpu_free() { nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1; }
while [ "$(gpu_free)" -lt 6000 ]; do sleep 60; done
echo "[train] $(date +%H:%M) start, $(gpu_free) MiB free"
$PY -u scripts/rsl_rl/train.py --task Mecanum-Tracking-TorqueRealLoaded-v0 --headless --seed 0 --num_envs 2048 \
    --run_name torque_real_loaded_seed0 --early_stop_patience 100 --early_stop_min_iters 200 > $LOG 2>&1 &
P=$!
while kill -0 $P 2> /dev/null; do
    if grep -qE "Error executing job|OutOfMemoryError|Traceback" $LOG; then sleep 60; kill -9 $P 2> /dev/null; fi
    if grep -q "Training time" $LOG; then sleep 300; kill -9 $P 2> /dev/null; fi  # Isaac sometimes hangs on exit
    sleep 30
done
grep -q "Training time" $LOG || { echo "[train] FAILED, see $LOG"; exit 1; }
echo "[train] $(date +%H:%M) done: $(ls -v logs/rsl_rl/mecanum_tracking_torque_real_loaded/*_torque_real_loaded_seed0/model_*.pt | tail -1)"
