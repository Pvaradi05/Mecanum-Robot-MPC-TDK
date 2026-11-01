#!/bin/bash
# The NMPC (--controller nmpc, mpc/nmpc.py; brought over from mecanum_tracking_ws_nmpc 2026-10-31) on the grid of
# tune_mpc_bo_turn.sh: 30 cm sideways + 0, 30, 70, 90, 120, 150, 175, 180 deg on the test sets. With the Bryson weights
# (against the LTV-MPC's: only the linearisation differs; the LTV-MPC lost 2 of 3 tuning paths at 150 deg) and with
# its own Bayesian optimisation's (logs/eval/nmpc_bo_table.md). In process (--mpc_workers 0: the workers are not
# bit-identical for the NMPC, nmpc_table.md). Waits for tune_mpc_bo_turn.sh (at most two Isaac runs next to the
# training), then the table of the whole grid -> logs/eval/turn_grid_table.md.
# Start detached: setsid nohup bash logs/runs/eval_turn_nmpc.sh > logs/runs/eval_turn_nmpc.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
BRYSON="--mpc_Q 40000 40000 3283 2500 2500 100"
NMPC_BO=$(grep -- "^--mpc_Q" logs/eval/nmpc_bo_table.md)
while pgrep -f tune_mpc_bo_turn.sh > /dev/null; do sleep 60; done
grid() {  # grid NAME CONTROLLER-OPTIONS...
    name=$1; shift
    for A in 0 30 70 90 120 150 175 180; do
        d=$(printf "%03d" $A); rad=$(awk "BEGIN { printf \"%.6f\", $A * atan2(0, -1) / 180 }")
        for SET in test_shapes test_dynamic_slow test_corners_slow; do
            $PY -u scripts/rsl_rl/eval_tracking.py "$@" --start_offset 0 0.3 $rad --out logs/eval/${name}_y30_psi$d/$SET \
                --traj_dir $R/$SET --headless > logs/runs/eval_${name}_y30_psi${d}_$SET.log 2>&1
            grep -qE "Traceback|PhysX error|out of memory" logs/runs/eval_${name}_y30_psi${d}_$SET.log \
                && echo "FAILED $name $A $SET"
        done
    done
}
grid nmpc_bryson --controller nmpc $BRYSON
grid nmpc_bo --controller nmpc $NMPC_BO
$PY scripts/tools/report_turn_grid.py --out logs/eval/turn_grid_table.md --controllers \
    "mpc_bryson=LTV-MPC, Bryson" "nmpc_bryson=NMPC, Bryson" "mpc_bo=LTV-MPC, BO (követésre)" \
    "nmpc_bo=NMPC, BO (követésre)" "mpc_boturn=LTV-MPC, BO (nagy szögekre)" "rl_turn_seed0=RL (±180°-on tanítva)" > /dev/null
echo "[nmpc grid] DONE"
