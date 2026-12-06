#!/bin/bash
# Thesis handoff 4, Step 7 (2026-12-05): horizon and sampling-time study of the LTV-MPC and the NMPC, final weights
# fixed (tuned at N = 10, T = 50 ms). ONE RUN AT A TIME, nothing else on the machine (N and T change the solve time).
#   horizon: N in {5, 10, 20, 30} (eval_tracking.py --mpc_N: the reference preview length = the MPC's N), T = 50 ms
#   sampling time: T in {25, 100} ms at N = 10 (--decimation 9 / 36 physics steps of 1/360 s; the references
#     regenerated with the TDK generators' --T, so that their step-averaged torques belong to the new T; the NMPC's
#     wall-clock budget 0.8 T = 20 / 80 ms)
#   scenarios: accuracy 0.10 m/s (ten paths; N = 10, T = 50 ms is the Step 6 timing run) and recovery 100 cm / 90 deg
#   (six paths, --max_deviation 2.0), --obs_noise, seed 0.
# -> logs/eval/thesis_horizon/<ctl>_N<NN>_<acc|rec>, <ctl>_T<TTT>_<acc|rec>
cd "$(dirname "$0")/../.."
source env.sh > /dev/null
E=logs/eval/thesis_horizon; L=logs/runs/thesis
mkdir -p $E $L
LTV_W=$(grep -- "^--mpc_Q" logs/eval/mpc_bo_bryson_noise_table.md)
NMPC_W=$(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md)
RAD90=$(awk "BEGIN { printf \"%.6f\", 90 * atan2(0, -1) / 180 }")
# references at T = 25 / 50 / 100 ms: the generator calls of logs/runs/eval_final_accuracy.sh at 0.1 m/s plus --T; the
# 50 ms set must be byte-identical to the TDK's (checked); recovery paths = their 0.10 m/s accuracy twins (Step 0)
for TT in 025 050 100; do
    T=$(awk "BEGIN { print $((10#$TT)) / 1000 }"); G=$E/gen_T$TT; P=$E/refs_T$TT; R=$E/refs_rec_T$TT  # 10#: no octal
    if [ ! -d $P ]; then
        $PY scripts/tools/gen_shape_references.py --speed 0.1 --T $T --out $G/shapes > /dev/null
        $PY scripts/tools/gen_corner_references.py --speed 0.1 --T $T --out $G/corners > /dev/null
        $PY scripts/tools/gen_dynamic_references.py --speed 0.1 --a_max 0.3 --shapes circle_small rose slalom --T $T \
            --out $G/dynamic > /dev/null
        mkdir -p $P $R
        for f in circle figure8 rounded_square sharp_square; do ln -sf $PWD/$G/shapes/$f.csv $P/shapes_$f.csv; done
        for f in sharp_square smooth straight_turn; do ln -sf $PWD/$G/corners/$f.csv $P/corners_$f.csv; done
        for f in circle_small rose slalom; do ln -sf $PWD/$G/dynamic/$f.csv $P/dynamic_$f.csv; done
        ln -sf $PWD/$P/shapes_circle.csv $R/circle.csv; ln -sf $PWD/$P/shapes_figure8.csv $R/figure8.csv
        ln -sf $PWD/$P/dynamic_rose.csv $R/rose.csv; ln -sf $PWD/$P/dynamic_slalom.csv $R/slalom.csv
        ln -sf $PWD/$P/shapes_sharp_square.csv $R/square_large.csv; ln -sf $PWD/$P/corners_sharp_square.csv $R/square_small.csv
    fi
done
for f in logs/eval/final_accuracy/refs_s100/*.csv; do
    cmp -s $f $E/refs_T050/$(basename $f) || { echo "[horizon] T = 50 ms references differ from the TDK's: $f"; exit 1; }
done
run() {  # run OUT OPTIONS...
    local out=$1; shift
    [ -e $E/$out ] && { echo "[skip] $out"; return; }
    nvidia-smi --query-compute-apps=pid --format=csv,noheader | grep -q . && echo "[horizon] WARNING: another GPU process"
    echo "[horizon] $out start $(date +%H:%M:%S) load $(cut -d' ' -f1-3 /proc/loadavg)"
    $PY -u scripts/rsl_rl/eval_tracking.py "$@" --obs_noise --out $E/$out --headless --kit_args "$KIT_PORTABLE" \
        > $L/horizon_$out.log 2>&1
    grep -qE "Traceback|PhysX error|out of memory|SystemExit" $L/horizon_$out.log && echo "FAILED $out"
}
for c in ltv nmpc; do
    if [ $c = ltv ]; then O="--controller mpc $LTV_W"; else O="--controller nmpc $NMPC_W"; fi
    for N in 05 10 20 30; do
        n=$((10#$N))
        [ $n -ne 10 ] && run ${c}_N${N}_acc $O --mpc_N $n --traj_dir $E/refs_T050
        run ${c}_N${N}_rec $O --mpc_N $n --traj_dir $E/refs_rec_T050 --start_offset 0 1 $RAD90 --max_deviation 2.0
    done
    for TT in 025 100; do
        d=$((10#$TT * 360 / 1000)); B=$(awk "BEGIN { print 0.8 * $((10#$TT)) / 1000 }")
        X=""; [ $c = nmpc ] && X="--nmpc_time_budget $B"
        run ${c}_T${TT}_acc $O --decimation $d $X --traj_dir $E/refs_T$TT
        run ${c}_T${TT}_rec $O --decimation $d $X --traj_dir $E/refs_rec_T$TT --start_offset 0 1 $RAD90 --max_deviation 2.0
    done
done
echo "[horizon] DONE $(date +%H:%M)"
