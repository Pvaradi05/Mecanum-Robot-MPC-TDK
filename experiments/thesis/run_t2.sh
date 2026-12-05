#!/bin/bash
# Task 2: the grid, then the ablation variants (each its own Isaac process). Logs in results/thesis/logs/.
cd "$(dirname "$0")/../.."
source env.sh > /dev/null
L=results/thesis/logs
run() { local tag=$1; shift; $PY experiments/thesis/t2_rolling_resistance.py --headless --kit_args "$KIT_PORTABLE" --tag $tag "$@" > $L/t2_$tag.log 2>&1; echo "[run_t2] $tag exit $? $(grep -o '\-> .*' $L/t2_$tag.log | tail -1)"; }
run grid
run abl_baseline --ablation
run abl_cd050 --ablation --contact_damping_scale 0.5
run abl_cd200 --ablation --contact_damping_scale 2.0
run abl_roller0 --ablation --roller_damping 0.0
