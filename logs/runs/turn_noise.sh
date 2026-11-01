#!/bin/bash
# Large heading errors with the policy's training observation noise on every controller (2026-10-31; eval_tracking.py
# --obs_noise, mpc_controller.MPCController._corrupt): the grid of tune_mpc_bo_turn.sh ran noise-free, the RL learnt with
# the noise, and with it the noise-free tuned weights fall apart (logs/eval/noise_comparison_table.md).
# 1) The Bayesian optimisation of tune_mpc_bo_turn.sh with the noise: the LTV-MPC warm-started from its noise-free one
#    (logs/tune_mpc/bo_turn), then the NMPC warm-started from that (tune_mpc_bo.py: the LTV-MPC's trials without s), on
#    the same objective (its du cap: 3 x the Bryson weights' torque change in the LTV-MPC run, with the noise).
# 2) Alongside, at most three Isaac processes at a time: the grid with the noise for the Bryson weights (both MPCs) and
#    the RL (torque_turn_seed0), then for each optimisation's best weights; the noise-free table without the NMPC's
#    tracking-tuned weights (stopped 2026-10-31) once eval_turn_ltv_rest.sh is done.
# 3) -> logs/eval/turn_grid_noise_table.md
# Start detached: setsid nohup bash logs/runs/turn_noise.sh > logs/runs/turn_noise.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
RUNS=logs/rsl_rl/mecanum_tracking_torque
TURN=$(ls -v $RUNS/*_torque_turn_seed0/model_*.pt | tail -1)
BRYSON="--mpc_Q 40000 40000 3283 2500 2500 100"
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
(while pgrep -f eval_turn_ltv_rest.sh > /dev/null; do sleep 60; done
 $PY scripts/tools/report_turn_grid.py --out logs/eval/turn_grid_table.md --controllers \
     "mpc_bryson=LTV-MPC, Bryson" "nmpc_bryson=NMPC, Bryson" "mpc_bo=LTV-MPC, BO (követésre)" \
     "mpc_boturn=LTV-MPC, BO (nagy szögekre)" "rl_turn_seed0=RL (±180°-on tanítva)" > /dev/null
 echo "[noise] noise-free table done"
 grid rl_turn_seed0_noise --controller policy --checkpoint $TURN
 grid mpc_bryson_noise --controller mpc $BRYSON) > logs/runs/turn_noise_laneA.out 2>&1 &
(grid nmpc_bryson_noise --controller nmpc $BRYSON
 while [ ! -s logs/eval/mpc_bo_turn_noise_table.md ]; do kill -0 $$ 2> /dev/null || exit; sleep 60; done
 grid mpc_boturn_noise --controller mpc $(best logs/eval/mpc_bo_turn_noise_table.md)) > logs/runs/turn_noise_laneB.out 2>&1 &
$PY -u scripts/tools/tune_mpc_bo.py --out $LTV_BO --batches ${BATCHES:-8} --batch 8 --workers 10 --eval_args=--obs_noise \
    --warm_from logs/tune_mpc/bo_turn/trials.jsonl --starts $STARTS --paths $PATHS
[ -s $LTV_BO/trials.jsonl ] || { echo "[noise] LTV-MPC optimisation FAILED"; exit 1; }
CAP=$($PY -c "import json; print(repr(3.0 * json.loads(open('$LTV_BO/trials.jsonl').readline())['du_rms_mnm']))")
$PY scripts/tools/tune_mpc_bo.py --out $LTV_BO --du_cap $CAP --report logs/eval/mpc_bo_turn_noise_table.md > /dev/null
echo "[noise] LTV-MPC: $(best logs/eval/mpc_bo_turn_noise_table.md) (du cap $CAP mNm)"
$PY -u scripts/tools/tune_mpc_bo.py --controller nmpc --out $NMPC_BO --batches ${BATCHES:-8} --batch 8 --workers 10 \
    --du_cap $CAP --eval_args=--obs_noise --warm_from $LTV_BO/trials.jsonl --starts $STARTS --paths $PATHS
[ -s $NMPC_BO/trials.jsonl ] || { echo "[noise] NMPC optimisation FAILED"; exit 1; }
$PY scripts/tools/tune_mpc_bo.py --controller nmpc --out $NMPC_BO --du_cap $CAP \
    --report logs/eval/nmpc_bo_turn_noise_table.md > /dev/null
echo "[noise] NMPC: $(best logs/eval/nmpc_bo_turn_noise_table.md)"
grid nmpc_boturn_noise --controller nmpc $(best logs/eval/nmpc_bo_turn_noise_table.md)
wait
$PY scripts/tools/report_turn_grid.py --out logs/eval/turn_grid_noise_table.md \
    --note "Minden irányító a policy tanítási megfigyelészajával (--obs_noise: ±5 mm / ±0.005 az előnézeten, ±0.01 a mért sebességen); az MPC-k zajjal hangolva." \
    --controllers "mpc_bryson_noise=LTV-MPC, Bryson" "nmpc_bryson_noise=NMPC, Bryson" \
    "mpc_boturn_noise=LTV-MPC, BO (nagy szögekre, zajjal)" "nmpc_boturn_noise=NMPC, BO (nagy szögekre, zajjal)" \
    "rl_turn_seed0_noise=RL (±180°-on tanítva)" > /dev/null
grep -h FAILED logs/runs/turn_noise_lane*.out
echo "[noise] DONE"
