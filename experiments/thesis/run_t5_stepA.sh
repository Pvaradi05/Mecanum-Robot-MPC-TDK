#!/bin/bash
# Handoff 3, Step A (after the reproducibility check nmpc_s0): the OF-NMPC with the NMPC's final weights at
# lambda in {0.05, 0.1, 0.2} x eval seeds {0, 1, 2}, and the NMPC (reference row) at seeds 1, 2; each run = the NMPC
# tuning's batch 0 through tune_mpc_bo.run_batch (experiments/thesis/t5_lambda_eval.py). Sequential: nothing else may run
# (the NMPC's 40 ms wall-clock budget). Extra lambdas (edge rule): EXTRA_LAMBDAS="0.02" bash run_t5_stepA.sh
cd "$(dirname "$0")/../.."
source env.sh > /dev/null
export INFRA_EVAL_ARGS="--kit_args '$KIT_PORTABLE'"
run() { $PY -u experiments/thesis/t5_lambda_eval.py "$@" 2>&1 | grep -E "\[stepA\]|Traceback|Error" ; }
if [ -z "$EXTRA_LAMBDAS" ]; then
    for s in 1 2; do run --controller nmpc --seed $s --tag nmpc_s$s; done
    LAMS="0.05 0.1 0.2"
else
    LAMS="$EXTRA_LAMBDAS"
fi
for l in $LAMS; do
    for s in 0 1 2; do run --controller ofnmpc --of_lambda $l --seed $s --tag of_l${l}_s$s; done
done
echo "[stepA] done"
