#!/bin/bash
# The optimisations of turn_noise.sh again, without s (2026-10-31): tune_mpc_bo.py still searched the LTV-MPC's
# torque-change penalty s although the MPC has no S since 2026-10-28; turn_noise.sh's optimisation stopped in its first
# batch, its grid lanes (Bryson weights, RL) go on. With the policy's training observation noise (--obs_noise):
# 1) the LTV-MPC, warm-started from its noise-free large-heading-error optimisation (logs/tune_mpc/bo_turn, s dropped);
# 2) the NMPC, warm-started from 1) on the same objective (its du cap: 3 x the Bryson weights' torque change in 1));
# each followed by the grid with its best weights, then the table -> logs/eval/turn_grid_noise_table.md.
# Start detached: setsid nohup bash logs/runs/turn_noise_bo.sh > logs/runs/turn_noise_bo.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
STARTS="track=0,0,0 y30_psi90=0,0.3,90 y30_psi150=0,0.3,150"
PATHS="tune_smooth_001_tangent tune_polygon_000_fixed tune_tight_000_fixed"
LTV_BO=logs/tune_mpc/bo_turn_noise
NMPC_BO=logs/tune_mpc/bo_nmpc_turn_noise
grid() {  # grid NAME CONTROLLER-OPTIONS...: every angle on every test set, with the noise -> logs/eval/NAME_y30_psiDDD/SET
    local name=$1 A d rad SET; shift
    for A in 0 30 70 90 120 150 175 180; do
        d=$(printf "%03d" $A); rad=$(awk "BEGIN { printf \"%.6f\", $A * atan2(0, -1) / 180 }")
        for SET in test_shapes test_dynamic_slow test_corners_slow; do
            $PY -u scripts/rsl_rl/eval_tracking.py "$@" --obs_noise --start_offset 0 0.3 $rad \
                --out logs/eval/${name}_y30_psi$d/$SET --traj_dir $R/$SET --headless \
                > logs/runs/eval_${name}_y30_psi${d}_$SET.log 2>&1
            grep -qE "Traceback|PhysX error|out of memory" logs/runs/eval_${name}_y30_psi${d}_$SET.log \
                && echo "FAILED $name $A $SET"
        done
    done
}
best() { grep -- "^--mpc_Q" $1; }
$PY -u scripts/tools/tune_mpc_bo.py --out $LTV_BO --batches ${BATCHES:-8} --batch 8 --workers 10 --eval_args=--obs_noise \
    --warm_from logs/tune_mpc/bo_turn/trials.jsonl --starts $STARTS --paths $PATHS
[ -s $LTV_BO/trials.jsonl ] || { echo "[noise bo] LTV-MPC optimisation FAILED"; exit 1; }
CAP=$($PY -c "import json; print(repr(3.0 * json.loads(open('$LTV_BO/trials.jsonl').readline())['du_rms_mnm']))")
$PY scripts/tools/tune_mpc_bo.py --out $LTV_BO --du_cap $CAP --report logs/eval/mpc_bo_turn_noise_table.md > /dev/null
echo "[noise bo] LTV-MPC: $(best logs/eval/mpc_bo_turn_noise_table.md) (du cap $CAP mNm)"
grid mpc_boturn_noise --controller mpc $(best logs/eval/mpc_bo_turn_noise_table.md) > logs/runs/turn_noise_bo_lane.out 2>&1 &
$PY -u scripts/tools/tune_mpc_bo.py --controller nmpc --out $NMPC_BO --batches ${BATCHES:-8} --batch 8 --workers 10 \
    --du_cap $CAP --eval_args=--obs_noise --warm_from $LTV_BO/trials.jsonl --starts $STARTS --paths $PATHS
[ -s $NMPC_BO/trials.jsonl ] || { echo "[noise bo] NMPC optimisation FAILED"; exit 1; }
$PY scripts/tools/tune_mpc_bo.py --controller nmpc --out $NMPC_BO --du_cap $CAP \
    --report logs/eval/nmpc_bo_turn_noise_table.md > /dev/null
echo "[noise bo] NMPC: $(best logs/eval/nmpc_bo_turn_noise_table.md)"
grid nmpc_boturn_noise --controller nmpc $(best logs/eval/nmpc_bo_turn_noise_table.md)
wait
while pgrep -f "bash logs/runs/turn_noise\.sh" > /dev/null; do sleep 60; done  # its grid lanes
$PY scripts/tools/report_turn_grid.py --out logs/eval/turn_grid_noise_table.md \
    --note "Minden irányító a policy tanítási megfigyelészajával (--obs_noise: ±5 mm / ±0.005 az előnézeten, ±0.01 a mért sebességen); az MPC-k zajjal, s nélkül hangolva." \
    --controllers "mpc_bryson_noise=LTV-MPC, Bryson" "nmpc_bryson_noise=NMPC, Bryson" \
    "mpc_boturn_noise=LTV-MPC, BO (nagy szögekre, zajjal)" "nmpc_boturn_noise=NMPC, BO (nagy szögekre, zajjal)" \
    "rl_turn_seed0_noise=RL (±180°-on tanítva)" > /dev/null
grep -h FAILED logs/runs/turn_noise_lane*.out logs/runs/turn_noise_bo_lane.out
echo "[noise bo] DONE"
