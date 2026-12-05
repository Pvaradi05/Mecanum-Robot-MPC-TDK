# Copy of the repository-root env.sh used for the thesis runs (source it from the repo root: source experiments/thesis/env_thesis.sh)
# source this before running anything:  source ~/mecanum_tracking_tdk/env.sh
# Uses bence.farkas's Isaac Lab env (read-only for us) but makes it import the package from THIS copy,
# overriding the editable install that points at ~/IsaacLab/mecanum_tracking_ws.
export MTDK_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
export PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
export PYTHONPATH="$MTDK_ROOT/source/mecanum_tracking_ws${PYTHONPATH:+:$PYTHONPATH}"
export ACADOS_SOURCE_DIR="${ACADOS_SOURCE_DIR:-$HOME/acados}"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cd "$MTDK_ROOT"
# the env's Kit data folder and /tmp/IsaacLab belong to bence.farkas (README "Másik felhasználó"):
export TMPDIR="$HOME/.cache/isaaclab_tmp"; mkdir -p "$TMPDIR"
export KIT_PORTABLE="--portable-root $HOME/.cache/isaacsim_portable"
cd "$MTDK_ROOT"
