#!/bin/bash
# Thesis handoff 4, Step 1 (2026-12-05): the offset-free NMPC (--controller ofnmpc --of_lambda 0.02 with the NMPC's
# weights, handoff 3 D37) through the three TDK scenarios with exactly the TDK lane definitions, and the seed spread.
#   recovery   (logs/runs/eval_final_recovery.sh):   6 paths x {30, 100} cm x {45, 90, 135, 170} deg, --max_deviation 2.0
#   accuracy   (logs/runs/eval_final_accuracy.sh):   10 paths x {0.05, 0.10, 0.12} m/s (the TDK's generated references)
#   robustness (logs/runs/eval_final_robustness.sh): 10 paths at 0.10 m/s x mass {0.6, 0.8, 1.2, 1.4}, friction
#              {0.3, 0.5, 0.7, 1.1}; nominal = accuracy 0.10 m/s (linked, as in the TDK)
#   seeds: accuracy 0.10 m/s, LTV-MPC, NMPC, OF-NMPC, RL with --seed 1 and --seed 2 (the TDK runs are seed 0)
# All with --obs_noise, fixed heading (the references), the TDK reference folders, weights from the same tables and the
# same checkpoint. Only addition: the Kit root of this account (--kit_args, D33). Four lanes in parallel, as the TDK
# (Step 0c: no budget hit in the TDK NMPC logs under that load; every lane's hits are reported by
# experiments/thesis/t6_step0c_budget.py). Never overwrites: an existing output folder is skipped.
# The thesis_* folders also link the TDK lanes, so the TDK report scripts read old and new lanes from one folder:
#   logs/eval/thesis_recovery/<ctl>_yDDD_psiAAA, logs/eval/thesis_accuracy/<ctl>_sSSS (+ <ctl>_seedK_s100),
#   logs/eval/thesis_robustness/<ctl>_<mass|friction>NNN, <ctl>_nominal
cd "$(dirname "$0")/../.."
source env.sh > /dev/null
REC=logs/eval/thesis_recovery; ACC=logs/eval/thesis_accuracy; ROB=logs/eval/thesis_robustness; L=logs/runs/thesis
mkdir -p $REC $ACC $ROB $L
# links to the TDK lanes and references (relative, read-only use)
ln -sfn ../final_recovery/refs $REC/refs
for d in logs/eval/final_recovery/{ltv,nmpc,rl,ltv_nmpcw}_y*; do ln -sfn ../final_recovery/$(basename $d) $REC/$(basename $d); done
for S in 050 100 120; do ln -sfn ../final_accuracy/refs_s$S $ACC/refs_s$S; done
for d in logs/eval/final_accuracy/{ltv,nmpc,rl,ltv_nmpcw}_s*; do ln -sfn ../final_accuracy/$(basename $d) $ACC/$(basename $d); done
for d in logs/eval/final_robustness/{ltv,nmpc,rl,ltv_nmpcw}_{mass,friction}*; do
    ln -sfn ../final_robustness/$(basename $d) $ROB/$(basename $d); done
for c in ltv nmpc rl ltv_nmpcw ofnmpc; do ln -sfn ../thesis_accuracy/${c}_s100 $ROB/${c}_nominal; done

LTV_W=$(grep -- "^--mpc_Q" logs/eval/mpc_bo_bryson_noise_table.md)
NMPC_W=$(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md)
TURN=$(ls -v logs/rsl_rl/mecanum_tracking_torque/*_torque_turn_seed0/model_*.pt | tail -1)
OF="--controller ofnmpc --of_lambda 0.02 $NMPC_W"
INFRA=(--kit_args "$KIT_PORTABLE")
run() {  # run OUT LOGNAME OPTIONS...
    local out=$1 log=$L/$2.log; shift 2
    [ -e $out ] && { echo "[skip] $out exists"; return; }
    $PY -u scripts/rsl_rl/eval_tracking.py "$@" --obs_noise --out $out --headless "${INFRA[@]}" > $log 2>&1
    grep -qE "Traceback|PhysX error|out of memory|SystemExit" $log && echo "FAILED $out"
}
rec() {  # rec NAME DISTANCES CONTROLLER-OPTIONS...
    local name=$1 dists=$2 D A rad out; shift 2
    for D in $dists; do for A in 45 90 135 170; do
        rad=$(awk "BEGIN { printf \"%.6f\", $A * atan2(0, -1) / 180 }")
        out=${name}_y$(printf "%03d" $D)_psi$(printf "%03d" $A)
        run $REC/$out rec_$out "$@" --start_offset 0 $(awk "BEGIN { print $D / 100 }") $rad --max_deviation 2.0 \
            --traj_dir $REC/refs
    done; done
}
acc() {  # acc NAME SPEEDS CONTROLLER-OPTIONS...
    local name=$1 speeds=$2 S; shift 2
    for S in $speeds; do run $ACC/${name}_s$S acc_${name}_s$S "$@" --traj_dir $ACC/refs_s$S; done
}
rob() {  # rob NAME KIND VALUES CONTROLLER-OPTIONS...
    local name=$1 kind=$2 vals=$3 v out opt; shift 3
    for v in $vals; do
        out=${name}_$kind$(awk "BEGIN { printf \"%03d\", $v * 100 }")
        if [ $kind = mass ]; then opt="--mass_scale $v"; else opt="--friction $v"; fi
        run $ROB/$out rob_$out "$@" $opt --traj_dir $ACC/refs_s100
    done
}
seed() {  # seed NAME K CONTROLLER-OPTIONS...: accuracy 0.10 m/s with --seed K -> NAME_seedK_s100
    local name=$1 k=$2; shift 2
    run $ACC/${name}_seed${k}_s100 acc_${name}_seed${k}_s100 "$@" --seed $k --traj_dir $ACC/refs_s100
}
echo "[thesis] start $(date +%H:%M) | OF-NMPC $OF | LTV-MPC $LTV_W | RL $TURN"
( rec ofnmpc 30 $OF; rob ofnmpc mass "0.6 0.8 1.2 1.4" $OF; echo "[thesis] lane A done $(date +%H:%M)" ) &
( rec ofnmpc 100 $OF; rob ofnmpc friction "0.3 0.5 0.7 1.1" $OF; echo "[thesis] lane B done $(date +%H:%M)" ) &
( acc ofnmpc "100 050 120" $OF; seed ltv 1 --controller mpc $LTV_W; seed ltv 2 --controller mpc $LTV_W
  seed nmpc 1 --controller nmpc $NMPC_W; echo "[thesis] lane C done $(date +%H:%M)" ) &
( seed nmpc 2 --controller nmpc $NMPC_W; seed ofnmpc 1 $OF; seed ofnmpc 2 $OF
  seed rl 1 --controller policy --checkpoint $TURN; seed rl 2 --controller policy --checkpoint $TURN
  echo "[thesis] lane D done $(date +%H:%M)" ) &
wait
echo "[thesis] DONE $(date +%H:%M)"
