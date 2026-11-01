#!/bin/bash
# Large heading errors (2026-10-30): the LTV-MPC linearises along the reference, so its model of where a wheel torque
# moves the robot is turned by the heading error (cos 30 deg = 0.87, beyond 90 deg it points backwards); the 30 deg of
# the earlier scenario hardly shows it.
# 1) The Bayesian optimisation of the MPC weights with initial errors (tools/tune_mpc_bo.py --starts): the tracking
#    error without one + 1 mm/s x the settling time from 30 cm + 90 deg and 30 cm + 150 deg, on one tuning path of each
#    kind, warm-started from logs/tune_mpc/bo. Alongside it, one run at a time, the grid with the Bryson weights and
#    the tracking-only BO weights (they do not depend on it).
# 2) The RL from heading errors up to 180 deg (Mecanum-Tracking-Torque-Turn-v0, torque_turn_seed0).
# 3) The grid with both: 30 cm sideways + 0, 30, 70, 90, 120, 150, 175, 180 deg on the test sets ->
#    logs/eval/turn_grid_table.md (tools/report_turn_grid.py).
# Start detached: setsid nohup bash logs/runs/tune_mpc_bo_turn.sh > logs/runs/tune_mpc_bo_turn.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
RUNS=logs/rsl_rl/mecanum_tracking_torque
BRYSON="--mpc_Q 40000 40000 3283 2500 2500 100"
OLD_BO="--mpc_Q 1e+07 1e+07 1e+06 17.5888 17.5888 15.22"
SETS="test_shapes test_dynamic_slow test_corners_slow"
ANGLES="0 30 70 90 120 150 175 180"
ev() {
    local name=$1; shift
    $PY -u scripts/rsl_rl/eval_tracking.py "$@" --headless > logs/runs/eval_$name.log 2>&1
    grep -qE "Traceback|PhysX error|out of memory" logs/runs/eval_$name.log && echo "FAILED $name"
}
grid() {  # grid NAME CONTROLLER-OPTIONS...: every angle on every test set -> logs/eval/NAME_y30_psiDDD/SET
    local name=$1 A d rad SET; shift  # local: ev's name overwrote it (2026-10-30 run, eval_turn_ltv_rest.sh)
    for A in $ANGLES; do
        d=$(printf "%03d" $A); rad=$(awk "BEGIN { printf \"%.6f\", $A * atan2(0, -1) / 180 }")
        for SET in $SETS; do
            ev ${name}_y30_psi${d}_$SET "$@" --start_offset 0 0.3 $rad --out logs/eval/${name}_y30_psi$d/$SET \
                --traj_dir $R/$SET
        done
    done
}
(grid mpc_bryson --controller mpc $BRYSON; grid mpc_bo --controller mpc $OLD_BO) > logs/runs/tune_mpc_bo_turn_lane.out 2>&1 &
$PY -u scripts/tools/tune_mpc_bo.py --out logs/tune_mpc/bo_turn --batches ${BATCHES:-8} --batch 8 --workers 10 \
    --warm_from logs/tune_mpc/bo/trials.jsonl --starts track=0,0,0 y30_psi90=0,0.3,90 y30_psi150=0,0.3,150 \
    --paths tune_smooth_001_tangent tune_polygon_000_fixed tune_tight_000_fixed
[ -s logs/tune_mpc/bo_turn/trials.jsonl ] || { echo "[turn] optimisation FAILED"; exit 1; }
$PY scripts/tools/tune_mpc_bo.py --out logs/tune_mpc/bo_turn --report logs/eval/mpc_bo_turn_table.md > /dev/null
NEW=$(grep -- "^--mpc_Q" logs/eval/mpc_bo_turn_table.md)
echo "[turn] best weights: $NEW"
wait
echo "[turn] training"
WANDB_USERNAME=varadipeter05-budapesti-m-szaki-s-gazdas-gtudom-nyi-egyetem $PY -u scripts/rsl_rl/train.py \
    --task Mecanum-Tracking-Torque-Turn-v0 --headless --seed 0 --num_envs 2048 --logger wandb \
    --log_project_name mecanum-tracking --run_name torque_turn_seed0 --video --video_interval 2400 \
    --early_stop_patience 100 --early_stop_min_iters 200 > logs/runs/torque_turn_seed0.log 2>&1
if grep -q "Training time" logs/runs/torque_turn_seed0.log; then
    TURN=$(ls -v $RUNS/*_torque_turn_seed0/model_*.pt | tail -1)
    echo "[turn] training done, $TURN"
    grid rl_turn_seed0 --controller policy --checkpoint $TURN > logs/runs/tune_mpc_bo_turn_lane2.out 2>&1 &
else
    echo "[turn] training FAILED, see logs/runs/torque_turn_seed0.log"
fi
grid mpc_boturn --controller mpc $NEW
wait
$PY scripts/tools/report_turn_grid.py --out logs/eval/turn_grid_table.md --controllers "mpc_bryson=MPC, Bryson" \
    "mpc_bo=MPC, BO (követésre)" "mpc_boturn=MPC, BO (nagy szögekre)" "rl_turn_seed0=RL (±180°-on tanítva)" > /dev/null
echo "[turn] DONE"
