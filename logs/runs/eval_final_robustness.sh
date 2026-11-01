#!/bin/bash
# Final evaluation 3 (2026-11-01): robustness to model errors. The robot body's mass scaled by 0.6, 0.8, 1.2, 1.4
# (friction nominal) and the rollers' friction coefficient 0.3, 0.5, 0.7, 1.1 (mass nominal), one at a time
# (eval_tracking.py --mass_scale / --friction: the training's randomization events at one value; the MPCs' models stay
# nominal). On the reference, with the observation noise, 0.1 m/s, the ten test paths of eval_final_accuracy.sh in one
# Isaac process; the nominal case is that run (final_accuracy/<ctl>_s100, linked). The controllers of
# eval_final_recovery.sh. -> logs/eval/final_robustness/<ctl>_<mass|friction>NNN/*.csv,
# logs/eval/final_robustness_table.md and robustness.{png,pdf} (tools/report_robustness.py)
# Start detached: setsid nohup bash logs/runs/eval_final_robustness.sh > logs/runs/eval_final_robustness.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
E=logs/eval/final_robustness
P=logs/eval/final_accuracy/refs_s100
mkdir -p $E
LTV_W=$(grep -- "^--mpc_Q" logs/eval/mpc_bo_bryson_noise_table.md)
NMPC_W=$(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md)
TURN=$(ls -v logs/rsl_rl/mecanum_tracking_torque/*_torque_turn_seed0/model_*.pt | tail -1)
lane() {  # lane NAME CONTROLLER-OPTIONS...: every model error -> $E/NAME_<mass|friction>NNN
    local name=$1 C out; shift
    ln -sfn $PWD/logs/eval/final_accuracy/${name}_s100 $E/${name}_nominal
    for C in "mass 0.6" "mass 0.8" "mass 1.2" "mass 1.4" "friction 0.3" "friction 0.5" "friction 0.7" "friction 1.1"; do
        set -- "${@}"  # keep the controller options
        local kind=${C% *} v=${C#* }
        out=${name}_$kind$(awk "BEGIN { printf \"%03d\", $v * 100 }")
        if [ $kind = mass ]; then opt="--mass_scale $v"; else opt="--friction $v"; fi
        $PY -u scripts/rsl_rl/eval_tracking.py "$@" --obs_noise $opt --out $E/$out --traj_dir $P --headless \
            > logs/runs/eval_final_$out.log 2>&1
        grep -qE "Traceback|PhysX error|out of memory|SystemExit" logs/runs/eval_final_$out.log && echo "FAILED $out"
        grep -h "model error" logs/runs/eval_final_$out.log | sed "s/^/[$out] /"
    done
    echo "[robustness] $name done"
}
echo "[robustness] LTV-MPC $LTV_W | NMPC $NMPC_W | RL $TURN"
lane ltv --controller mpc $LTV_W &
lane nmpc --controller nmpc $NMPC_W &
lane rl --controller policy --checkpoint $TURN &
lane ltv_nmpcw --controller mpc $NMPC_W &
wait
$PY scripts/tools/report_robustness.py --eval_dir $E --out logs/eval/final_robustness_table.md \
    --controllers "ltv=LTV-MPC" "nmpc=NMPC" "rl=RL" "ltv_nmpcw=LTV-MPC (NMPC weights)" > /dev/null
# the figures without the LTV-MPC with the NMPC weights (2026-11-01: only the three controllers in the thesis)
$PY scripts/tools/report_robustness.py --eval_dir $E --fig_dir $E --controllers "ltv=LTV-MPC" "nmpc=NMPC" "rl=RL" > /dev/null  # robustness.{png,pdf}
echo "[robustness] DONE $(date +%H:%M)"
