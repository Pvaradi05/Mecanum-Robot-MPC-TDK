#!/bin/bash
# Thesis handoff 4, Step 0b (2026-12-05): reproducibility of the TDK final evaluation. The LTV-MPC, the NMPC and the RL
# on the recovery start 100 cm / 135 deg (six paths, logs/runs/eval_final_recovery.sh) and on the accuracy case 0.10 m/s
# (ten paths, logs/runs/eval_final_accuracy.sh), with exactly those lanes' options (weights from the same tables, the
# same checkpoint, the same reference folders, --obs_noise, --max_deviation 2.0 for recovery, seed 0). The three lanes
# run in parallel, as in the TDK (four lanes there; Step 0c: no budget hit in the TDK NMPC logs). Only addition: the
# Kit root of this account (--kit_args, D33), which does not change the evaluation.
# -> logs/eval/thesis_repro/<ctl>_y100_psi135, <ctl>_s100; compared by experiments/thesis/t6_step0b_compare.py
cd "$(dirname "$0")/../.."
source env.sh > /dev/null
E=logs/eval/thesis_repro
mkdir -p $E logs/runs/thesis
LTV_W=$(grep -- "^--mpc_Q" logs/eval/mpc_bo_bryson_noise_table.md)
NMPC_W=$(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md)
TURN=$(ls -v logs/rsl_rl/mecanum_tracking_torque/*_torque_turn_seed0/model_*.pt | tail -1)
rad=$(awk "BEGIN { printf \"%.6f\", 135 * atan2(0, -1) / 180 }")
lane() {  # lane NAME CONTROLLER-OPTIONS...
    local name=$1; shift
    [ -e $E/${name}_y100_psi135 ] || $PY -u scripts/rsl_rl/eval_tracking.py "$@" --obs_noise --start_offset 0 1 $rad \
        --max_deviation 2.0 --out $E/${name}_y100_psi135 --traj_dir logs/eval/final_recovery/refs --headless \
        --kit_args "$KIT_PORTABLE" > logs/runs/thesis/repro_${name}_y100_psi135.log 2>&1
    [ -e $E/${name}_s100 ] || $PY -u scripts/rsl_rl/eval_tracking.py "$@" --obs_noise --out $E/${name}_s100 \
        --traj_dir logs/eval/final_accuracy/refs_s100 --headless --kit_args "$KIT_PORTABLE" \
        > logs/runs/thesis/repro_${name}_s100.log 2>&1
    grep -lE "Traceback|PhysX error|out of memory|SystemExit" logs/runs/thesis/repro_${name}_*.log && echo "FAILED $name"
    echo "[repro] $name done $(date +%H:%M)"
}
echo "[repro] LTV-MPC $LTV_W | NMPC $NMPC_W | RL $TURN"
lane ltv --controller mpc $LTV_W &
lane nmpc --controller nmpc $NMPC_W &
lane rl --controller policy --checkpoint $TURN &
wait
echo "[repro] DONE $(date +%H:%M)"
