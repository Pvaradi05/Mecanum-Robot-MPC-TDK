#!/bin/bash
# Final evaluation 1 (2026-10-31): recovery from large initial errors. 30 cm and 100 cm sideways (perpendicular to the
# reference, to its left) + 45, 90, 135, 170 deg, with the observation noise, 0.1 m/s, fixed heading, on six paths in one
# Isaac process: two polygons (the 1.5 m and the 0.6 m sharp square), two smooth (circle, figure eight) and two tight
# (rose, slalom). The LTV-MPC and the NMPC with the best weights of their own Bryson-index optimisation, the LTV-MPC also
# with the NMPC's weights (same weights: only the linearisation differs), the RL torque_turn_seed0. Lost above 2 m.
# -> logs/eval/final_recovery/<ctl>_yDDD_psiAAA/*.csv, logs/eval/final_recovery_table.md (tools/report_recovery.py)
# Start detached: setsid nohup bash logs/runs/eval_final_recovery.sh > logs/runs/eval_final_recovery.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=$PWD/source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
E=logs/eval/final_recovery
P=$E/refs
mkdir -p $P
ln -sf $R/test_shapes/sharp_square.csv $P/square_large.csv
ln -sf $R/test_corners_slow/sharp_square.csv $P/square_small.csv
ln -sf $R/test_shapes/circle.csv $P/circle.csv
ln -sf $R/test_shapes/figure8.csv $P/figure8.csv
ln -sf $R/test_dynamic_slow/rose.csv $P/rose.csv
ln -sf $R/test_dynamic_slow/slalom.csv $P/slalom.csv
LTV_W=$(grep -- "^--mpc_Q" logs/eval/mpc_bo_bryson_noise_table.md)
NMPC_W=$(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md)
TURN=$(ls -v logs/rsl_rl/mecanum_tracking_torque/*_torque_turn_seed0/model_*.pt | tail -1)
lane() {  # lane NAME CONTROLLER-OPTIONS...: every start -> $E/NAME_yDDD_psiAAA
    local name=$1 D A rad out; shift
    for D in 30 100; do
        for A in 45 90 135 170; do
            rad=$(awk "BEGIN { printf \"%.6f\", $A * atan2(0, -1) / 180 }")
            out=${name}_y$(printf "%03d" $D)_psi$(printf "%03d" $A)
            $PY -u scripts/rsl_rl/eval_tracking.py "$@" --obs_noise --start_offset 0 $(awk "BEGIN { print $D / 100 }") $rad \
                --max_deviation 2.0 --out $E/$out --traj_dir $P --headless > logs/runs/eval_final_$out.log 2>&1
            grep -qE "Traceback|PhysX error|out of memory" logs/runs/eval_final_$out.log && echo "FAILED $out"
        done
    done
    echo "[recovery] $name done"
}
echo "[recovery] LTV-MPC $LTV_W | NMPC $NMPC_W | RL $TURN"
lane ltv --controller mpc $LTV_W &
lane nmpc --controller nmpc $NMPC_W &
lane rl --controller policy --checkpoint $TURN &
lane ltv_nmpcw --controller mpc $NMPC_W &
wait
$PY scripts/tools/report_recovery.py --eval_dir $E --out logs/eval/final_recovery_table.md --controllers \
    "ltv=LTV-MPC" "nmpc=NMPC" "rl=RL" "ltv_nmpcw=LTV-MPC (az NMPC súlyaival)" > /dev/null
$PY scripts/tools/report_recovery.py --eval_dir $E --fig_dir $E --controllers "ltv=LTV-MPC" "nmpc=NMPC" "rl=RL" > /dev/null  # recovery.{png,pdf}
echo "[recovery] DONE $(date +%H:%M)"
