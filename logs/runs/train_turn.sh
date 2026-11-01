#!/bin/bash
# torque_turn_seed0 again (2026-10-31): the launch in tune_mpc_bo_turn.sh (2026-10-30 22:11) ran out of GPU memory at
# its first update next to another user's processes (~7.4 GB; log: torque_turn_seed0_oom.log) and then hung in the
# Isaac shutdown for 16 h. Here: start only with >= 9 GB free GPU memory, kill a run whose log shows an error (or that
# does not exit after training), up to 3 attempts; no --video (less GPU memory). Then the initial-error grid with the
# policy and the table of tune_mpc_bo_turn.sh. Start detached: setsid nohup bash logs/runs/train_turn.sh > ... &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
RUNS=logs/rsl_rl/mecanum_tracking_torque
LOG=logs/runs/torque_turn_seed0.log
gpu_free() { nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1; }
for try in 1 2 3; do
    while [ "$(gpu_free)" -lt 9000 ]; do sleep 60; done
    echo "[train] attempt $try, $(gpu_free) MiB free"
    WANDB_USERNAME=varadipeter05-budapesti-m-szaki-s-gazdas-gtudom-nyi-egyetem $PY -u scripts/rsl_rl/train.py \
        --task Mecanum-Tracking-Torque-Turn-v0 --headless --seed 0 --num_envs 2048 --logger wandb \
        --log_project_name mecanum-tracking --run_name torque_turn_seed0 \
        --early_stop_patience 100 --early_stop_min_iters 200 > $LOG 2>&1 &
    P=$!
    while kill -0 $P 2> /dev/null; do
        if grep -qE "Error executing job|OutOfMemoryError|Traceback" $LOG; then sleep 60; kill -9 $P 2> /dev/null; fi
        if grep -q "Training time" $LOG; then sleep 300; kill -9 $P 2> /dev/null; fi
        sleep 30
    done
    grep -q "Training time" $LOG && break
    mv $LOG logs/runs/torque_turn_seed0_fail$try.log
    echo "[train] attempt $try failed, see logs/runs/torque_turn_seed0_fail$try.log"
done
grep -q "Training time" $LOG || { echo "[train] FAILED"; exit 1; }
TURN=$(ls -v $RUNS/*_torque_turn_seed0/model_*.pt | tail -1)
echo "[train] done, $TURN"
while pgrep -f tune_mpc_bo_turn.sh > /dev/null; do sleep 60; done  # its MPC grid first (and its table)
for A in 0 30 70 90 120 150 175 180; do
    d=$(printf "%03d" $A); rad=$(awk "BEGIN { printf \"%.6f\", $A * atan2(0, -1) / 180 }")
    for SET in test_shapes test_dynamic_slow test_corners_slow; do
        $PY -u scripts/rsl_rl/eval_tracking.py --controller policy --checkpoint $TURN --start_offset 0 0.3 $rad \
            --out logs/eval/rl_turn_seed0_y30_psi$d/$SET --traj_dir $R/$SET --headless \
            > logs/runs/eval_rl_turn_seed0_y30_psi${d}_$SET.log 2>&1
        grep -qE "Traceback|PhysX error|out of memory" logs/runs/eval_rl_turn_seed0_y30_psi${d}_$SET.log \
            && echo "FAILED rl_turn_seed0 $A $SET"
    done
done
$PY scripts/tools/report_turn_grid.py --out logs/eval/turn_grid_table.md --controllers \
    "mpc_bryson=LTV-MPC, Bryson" "nmpc_bryson=NMPC, Bryson" "mpc_bo=LTV-MPC, BO (követésre)" \
    "nmpc_bo=NMPC, BO (követésre)" "mpc_boturn=LTV-MPC, BO (nagy szögekre)" "rl_turn_seed0=RL (±180°-on tanítva)" > /dev/null
echo "[train] DONE"
