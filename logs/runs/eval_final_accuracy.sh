#!/bin/bash
# Final evaluation 2 (2026-10-31): tracking accuracy and torques. The robot starts on the reference, with the observation
# noise, fixed heading, at 0.05, 0.10 and 0.12 m/s, on the ten test paths in one Isaac process: smooth (circle, figure
# eight, rounded square, smooth), sharp corners (the two sharp squares, straight + turn), tight (small circle, rose,
# slalom). The references of the other speeds come from the generators of the test sets with --speed (at 0.1 m/s they
# give the test sets byte for byte), so their reference torques hold: the MPC refuses --time_scale != 1. The reference
# wheel speeds stay <= 5.6 rad/s. The controllers of eval_final_recovery.sh.
# -> logs/eval/final_accuracy/<ctl>_sSSS/*.csv, logs/eval/final_accuracy_table.md and figures (tools/report_accuracy.py)
# Start detached: setsid nohup bash logs/runs/eval_final_accuracy.sh > logs/runs/eval_final_accuracy.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
E=logs/eval/final_accuracy
for S in 050 100 120; do
    v=$(awk "BEGIN { print $S / 1000 }")
    G=$E/gen_s$S
    $PY scripts/tools/gen_shape_references.py --speed $v --out $G/shapes
    $PY scripts/tools/gen_corner_references.py --speed $v --out $G/corners
    $PY scripts/tools/gen_dynamic_references.py --speed $v --a_max 0.3 --shapes circle_small rose slalom --out $G/dynamic
    P=$E/refs_s$S
    mkdir -p $P
    for f in circle figure8 rounded_square sharp_square; do ln -sf $PWD/$G/shapes/$f.csv $P/shapes_$f.csv; done
    for f in sharp_square smooth straight_turn; do ln -sf $PWD/$G/corners/$f.csv $P/corners_$f.csv; done
    for f in circle_small rose slalom; do ln -sf $PWD/$G/dynamic/$f.csv $P/dynamic_$f.csv; done
    [ "$(ls $P/*.csv | wc -l)" -eq 10 ] || { echo "[accuracy] references at $v m/s incomplete"; exit 1; }
done
LTV_W=$(grep -- "^--mpc_Q" logs/eval/mpc_bo_bryson_noise_table.md)
NMPC_W=$(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md)
TURN=$(ls -v logs/rsl_rl/mecanum_tracking_torque/*_torque_turn_seed0/model_*.pt | tail -1)
lane() {  # lane NAME CONTROLLER-OPTIONS...: every speed -> $E/NAME_sSSS
    local name=$1 S out; shift
    for S in 050 100 120; do
        out=${name}_s$S
        $PY -u scripts/rsl_rl/eval_tracking.py "$@" --obs_noise --out $E/$out --traj_dir $E/refs_s$S --headless \
            > logs/runs/eval_final_$out.log 2>&1
        grep -qE "Traceback|PhysX error|out of memory|SystemExit" logs/runs/eval_final_$out.log && echo "FAILED $out"
    done
    echo "[accuracy] $name done"
}
echo "[accuracy] LTV-MPC $LTV_W | NMPC $NMPC_W | RL $TURN"
lane ltv --controller mpc $LTV_W &
lane nmpc --controller nmpc $NMPC_W &
lane rl --controller policy --checkpoint $TURN &
lane ltv_nmpcw --controller mpc $NMPC_W &
wait
$PY scripts/tools/report_accuracy.py --eval_dir $E --out logs/eval/final_accuracy_table.md \
    --controllers "ltv=LTV-MPC" "nmpc=NMPC" "rl=RL" "ltv_nmpcw=LTV-MPC (NMPC weights)" > /dev/null
# the figures without the LTV-MPC with the NMPC weights (2026-11-01: only the three controllers in the thesis)
$PY scripts/tools/report_accuracy.py --eval_dir $E --fig_dir $E --controllers "ltv=LTV-MPC" "nmpc=NMPC" "rl=RL" > /dev/null  # accuracy_{pose,velocity}, torque_{cdf,pdf}
echo "[accuracy] DONE $(date +%H:%M)"
