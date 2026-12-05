#!/bin/bash
# Thesis handoff 4, Step 1 audit (D41): rerun of the one lane with a 40 ms budget hit under the four-lane load
# (thesis_recovery/ofnmpc_y100_psi170, slalom t = 13.65 s), alone on the machine, with the identical command, into
# logs/eval/thesis_rerun/ (the parallel run stays where it is).
cd "$(dirname "$0")/../.."
source env.sh > /dev/null
OUT=logs/eval/thesis_rerun; L=logs/runs/thesis; mkdir -p $OUT $L
NMPC_W=$(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md)
out=$OUT/ofnmpc_y100_psi170
[ -e $out ] && { echo "[skip] $out exists"; exit 0; }
rad=$(awk "BEGIN { printf \"%.6f\", 170 * atan2(0, -1) / 180 }")
$PY -u scripts/rsl_rl/eval_tracking.py --controller ofnmpc --of_lambda 0.02 $NMPC_W \
    --start_offset 0 1 $rad --max_deviation 2.0 --traj_dir logs/eval/thesis_recovery/refs \
    --obs_noise --out $out --headless --kit_args "$KIT_PORTABLE" > $L/rerun_ofnmpc_y100_psi170.log 2>&1
grep -qE "Traceback|PhysX error|out of memory|SystemExit" $L/rerun_ofnmpc_y100_psi170.log && echo "FAILED $out"
echo "[rerun] done $(date +%H:%M)"
