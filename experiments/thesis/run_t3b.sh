#!/bin/bash
# Task 3b: closed-loop logs of the EXISTING LTV-MPC and NMPC (scripts/rsl_rl/eval_tracking.py, unchanged), decision D4:
# TDK final weights, nominal mass/friction, no observation noise, 0.1 m/s.
#   fixed heading:   the ten TDK test paths of logs/runs/eval_final_accuracy.sh (regenerated with the same generators
#                    and options; compared byte for byte with the TDK's copies when those are readable)
#   tangent heading: refs/test_tangent (circle, ellipse, figure8, square) + the tight curves with --heading tangent
# -> results/thesis/03_model_validation/closed_loop_logs/<run id>/{ltv,nmpc}_{fixed,tangent}/*.csv
# Options (follow-up 1, 2026-12-05; default = the first run):
#   --align_tangent   generate the tangent tight curves with gen_dynamic_references.py --align_start (travel along +xi)
#   --tangent_only    run only the two tangent lanes (the fixed-heading logs of the first run are reused)
ALIGN=""; LANES="fixed tangent"
for a in "$@"; do
    case $a in --align_tangent) ALIGN="--align_start";; --tangent_only) LANES="tangent";; *) echo "unknown $a"; exit 1;; esac
done
cd "$(dirname "$0")/../.."
source env.sh > /dev/null
ID=$(date +%Y%m%d_%H%M%S)$([ -n "$ALIGN" ] && echo _aligned)
B=results/thesis/03_model_validation/closed_loop_logs/$ID
G=$B/refs_gen
mkdir -p $B/refs_fixed $B/refs_tangent $G
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
$PY scripts/tools/gen_shape_references.py --speed 0.1 --out $G/shapes > $B/gen.log
$PY scripts/tools/gen_corner_references.py --speed 0.1 --out $G/corners >> $B/gen.log
$PY scripts/tools/gen_dynamic_references.py --speed 0.1 --a_max 0.3 --shapes circle_small rose slalom --out $G/dynamic >> $B/gen.log
$PY scripts/tools/gen_dynamic_references.py --speed 0.1 --a_max 0.3 --heading tangent $ALIGN --shapes circle_small rose slalom --out $G/dynamic_tangent >> $B/gen.log
$PY experiments/thesis/check_heading.py $G/dynamic_tangent/*.csv --json $B/heading_check_tangent.json > /dev/null
for f in circle figure8 rounded_square sharp_square; do cp $G/shapes/$f.csv $B/refs_fixed/shapes_$f.csv; done
for f in sharp_square smooth straight_turn; do cp $G/corners/$f.csv $B/refs_fixed/corners_$f.csv; done
for f in circle_small rose slalom; do cp $G/dynamic/$f.csv $B/refs_fixed/dynamic_$f.csv; done
for f in circle ellipse figure8 square; do cp $R/test_tangent/$f.csv $B/refs_tangent/shapes_$f.csv; done
for f in circle_small rose slalom; do cp $G/dynamic_tangent/$f.csv $B/refs_tangent/dynamic_$f.csv; done
TDK=logs/eval/final_accuracy/refs_s100
if [ -d $TDK ]; then
    for f in $B/refs_fixed/*.csv; do cmp -s $f $TDK/$(basename $f) && echo "same as TDK: $(basename $f)" || echo "DIFFERS from TDK: $(basename $f)"; done > $B/refs_vs_tdk.txt
fi
LTV_W=$(grep -- "^--mpc_Q" logs/eval/mpc_bo_bryson_noise_table.md)
NMPC_W=$(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md)
echo "LTV: $LTV_W | NMPC: $NMPC_W" > $B/weights.txt
lane() {  # lane NAME HEADING CONTROLLER-OPTIONS...
    local name=$1 hd=$2; shift 2
    $PY -u scripts/rsl_rl/eval_tracking.py "$@" --out $B/${name}_$hd --traj_dir $B/refs_$hd --headless \
        --kit_args "$KIT_PORTABLE" > $B/${name}_$hd.log 2>&1
    echo "[t3b] ${name}_$hd exit $? $(grep -c '' $B/${name}_$hd/*.csv 2>/dev/null | wc -l) csv"
}
for hd in $LANES; do
    lane ltv $hd --controller mpc $LTV_W &
    lane nmpc $hd --controller nmpc $NMPC_W &
done
wait
echo "[t3b] done -> $B"
