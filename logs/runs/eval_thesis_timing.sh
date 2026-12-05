#!/bin/bash
# Thesis handoff 4, Step 6 (2026-12-05): computation time. The ten accuracy paths at 0.10 m/s (the TDK lane definition,
# --obs_noise, seed 0) for the LTV-MPC, the NMPC, the OF-NMPC and the RL, ONE AT A TIME with nothing else on the machine,
# --mpc_workers as in the evaluation (default 0: all ten controllers stepped in the Isaac process, one after another).
# compute_ms: the MPC's whole step (info["step_ms"]), the policy's single-observation CPU forward pass (eval_tracking.py).
# Also the N = 10 point of the horizon study (Step 7). -> logs/eval/thesis_timing/<ctl>_s100, hardware.txt
cd "$(dirname "$0")/../.."
source env.sh > /dev/null
E=logs/eval/thesis_timing; L=logs/runs/thesis
mkdir -p $E $L
ln -sfn ../final_accuracy/refs_s100 $E/refs_s100
LTV_W=$(grep -- "^--mpc_Q" logs/eval/mpc_bo_bryson_noise_table.md)
NMPC_W=$(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md)
TURN=$(ls -v logs/rsl_rl/mecanum_tracking_torque/*_torque_turn_seed0/model_*.pt | tail -1)
{
    echo "date: $(date -Is)"; echo "host load before: $(uptime)"
    lscpu | grep -E "Model name|^CPU\(s\)|Thread|Core|Socket|MHz"
    nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader
    echo "os: $(uname -srvmo)"; grep PRETTY_NAME /etc/os-release
    $PY -c "import sys, casadi, numpy; print('python', sys.version.split()[0]); print('casadi', casadi.__version__); print('numpy', numpy.__version__)"
    $PY -c "import importlib.metadata as m; print('quadprog', m.version('quadprog'))" 2>&1 | tail -1
    $PY -c "import importlib.metadata as m; print('acados_template', m.version('acados_template'))" 2>&1 | tail -1
    echo "acados source: $ACADOS_SOURCE_DIR $(git -C $ACADOS_SOURCE_DIR describe --tags --always 2>/dev/null)"
    $PY -c "import torch; print('torch', torch.__version__, 'threads', torch.get_num_threads())"
    echo "mpc_workers: 0 (eval_tracking.py default, as in the TDK and Step 1 lanes)"
} > $E/hardware.txt 2>&1
run() {  # run NAME OPTIONS...
    local name=$1; shift
    [ -e $E/${name}_s100 ] && { echo "[skip] $name"; return; }
    nvidia-smi --query-compute-apps=pid --format=csv,noheader | grep -q . && echo "[timing] WARNING: another GPU process"
    echo "[timing] $name start $(date +%H:%M:%S) load $(cut -d' ' -f1-3 /proc/loadavg)"
    $PY -u scripts/rsl_rl/eval_tracking.py "$@" --obs_noise --out $E/${name}_s100 --traj_dir $E/refs_s100 --headless \
        --kit_args "$KIT_PORTABLE" > $L/timing_$name.log 2>&1
    grep -qE "Traceback|PhysX error|out of memory|SystemExit" $L/timing_$name.log && echo "FAILED $name"
}
run ltv --controller mpc $LTV_W
run nmpc --controller nmpc $NMPC_W
run ofnmpc --controller ofnmpc --of_lambda 0.02 $NMPC_W
run rl --controller policy --checkpoint $TURN
echo "[timing] DONE $(date +%H:%M)"
