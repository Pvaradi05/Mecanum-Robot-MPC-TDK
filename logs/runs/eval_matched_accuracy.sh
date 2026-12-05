#!/bin/bash
# Accuracy and torques of the RL with the NMPC's weight ratios (torque_matched_seed0, 2026-11-18) against the NMPC: the
# protocol of final evaluation 2 (eval_final_accuracy.sh: on the path, observation noise, fixed heading, its references
# and the same ten-path layout), at 0.10 and 0.12 m/s; the NMPC's runs are those of the final evaluation (same
# protocol, not rerun). The figures and table use five of the paths (circle, figure eight, sharp square,
# straight + turn, rose): tools/report_matched_accuracy.py.
# -> logs/eval/matched_accuracy/, logs/eval/matched_accuracy_table.md
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
F=logs/eval/final_accuracy
E=logs/eval/matched_accuracy
CKPT=$(ls -v logs/rsl_rl/mecanum_tracking_torque/*_torque_matched_seed0/model_*.pt | tail -1)
PATHS="shapes_circle shapes_figure8 shapes_sharp_square corners_straight_turn dynamic_rose"
mkdir -p $E/raw
for S in 100 120; do
    $PY -u scripts/rsl_rl/eval_tracking.py --controller policy --checkpoint $CKPT --obs_noise --out $E/raw/rl_s$S \
        --traj_dir $F/refs_s$S --headless > logs/runs/eval_matched_rl_s$S.log 2>&1 &
done
wait
for S in 100 120; do
    grep -qE "Traceback|PhysX error|out of memory" logs/runs/eval_matched_rl_s$S.log && echo "FAILED rl_s$S"
    ln -sfn $PWD/$F/refs_s$S $E/refs_s$S
    mkdir -p $E/rl_s$S $E/nmpc_s$S
    for p in $PATHS; do
        ln -sf $PWD/$E/raw/rl_s$S/$p.csv $E/rl_s$S/$p.csv
        ln -sf $PWD/$F/nmpc_s$S/$p.csv $E/nmpc_s$S/$p.csv
    done
done
$PY scripts/tools/report_matched_accuracy.py --eval_dir $E --fig_dir $E --out logs/eval/matched_accuracy_table.md
echo "[matched] DONE $(date +%H:%M)"
