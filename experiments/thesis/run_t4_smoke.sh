#!/bin/bash
# Handoff 2, smoke checks S1-S4 (behaviour of the implementation, not the evaluation). Mecanum-Tracking-Torque-Eval-v0,
# nominal mass and friction, no noise, 0.1 m/s, the NMPC's TDK final weights for both controllers, lambda = 0.1.
#   S1  test_tangent circle (constant body velocity along +xi) + a straight line: stop_go of gen_dynamic_references.py at
#       --speed 0.1 (forward / backward / forward sprints of 0.7 m along +X, fixed heading; decision D22)
#   S2  corners_sharp_square, fixed heading (the Task 3b table)
#   S3  rose, tangent heading, aligned (--align_start), from rest (the aligned Task 3b table)
#   S4  initial-offset recovery as in logs/runs/eval_final_recovery.sh: --start_offset 0 0.3 1.5708 (30 cm, 90 deg),
#       --max_deviation 2.0, on its circle (test_shapes/circle.csv), here without noise
# -> results/thesis/04_ofnmpc/smoke/<id>/{nmpc,ofnmpc}_{s123,s4}/*.csv; analysis: experiments/thesis/t4_smoke_analyze.py
cd "$(dirname "$0")/../.."
source env.sh > /dev/null
C=results/thesis/03_model_validation/closed_loop_logs
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
B=results/thesis/04_ofnmpc/smoke/$(date +%Y%m%d_%H%M%S)
mkdir -p $B/refs_s123 $B/refs_s4 $B/gen
git rev-parse HEAD > $B/commit.txt
$PY scripts/tools/gen_dynamic_references.py --speed 0.1 --shapes stop_go --out $B/gen > $B/gen.log
cp $C/20261205_095622_aligned/refs_tangent/shapes_circle.csv $B/refs_s123/s1_circle_tangent.csv
cp $B/gen/stop_go.csv $B/refs_s123/s1_straight_stop_go.csv
cp $C/20261205_092015/refs_fixed/corners_sharp_square.csv $B/refs_s123/s2_corners_sharp_square.csv
cp $C/20261205_095622_aligned/refs_tangent/dynamic_rose.csv $B/refs_s123/s3_rose_tangent_aligned.csv
cp $R/test_shapes/circle.csv $B/refs_s4/s4_circle_fixed.csv
NMPC_W=$(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md)
echo "$NMPC_W --of_lambda 0.1" > $B/settings.txt
run() {  # run NAME CONTROLLER TRAJ_DIR EXTRA...
    local name=$1 ctl=$2 dir=$3; shift 3
    $PY -u scripts/rsl_rl/eval_tracking.py --controller $ctl $NMPC_W --out $B/$name --traj_dir $dir --headless \
        --kit_args "$KIT_PORTABLE" "$@" > $B/$name.log 2>&1
    echo "[smoke] $name exit $? $(grep -o 'lost: .*' $B/$name.log | tail -1)"
}
run nmpc_s123 nmpc $B/refs_s123 &
run ofnmpc_s123 ofnmpc $B/refs_s123 --of_lambda 0.1 &
wait
run nmpc_s4 nmpc $B/refs_s4 --start_offset 0 0.3 1.5708 --max_deviation 2.0 &
run ofnmpc_s4 ofnmpc $B/refs_s4 --start_offset 0 0.3 1.5708 --max_deviation 2.0 --of_lambda 0.1 &
wait
echo "[smoke] done -> $B"
