#!/usr/bin/env bash
# Throttled BA-LINS bag eval: ≤2 cores, nice 19, single job.
# Usage:
#   ./scripts/run_eval_throttled.sh <config.yaml> <bag.bag> [logfile]
set -euo pipefail

CONFIG="${1:?config yaml}"
BAG="${2:?bag file}"
LOG="${3:-/tmp/ba_lins_throttled.log}"

source /opt/ros/noetic/setup.bash
source "${HOME}/ws_livox/devel/setup.bash"
source "${HOME}/BA-LINS_ws/devel/setup.bash"
export LD_LIBRARY_PATH="${HOME}/.local/lib:${LD_LIBRARY_PATH:-}"

# Cap BLAS / OpenMP / Eigen / TBB-ish parallelism
export OMP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=2
export MKL_NUM_THREADS=2
export VECLIB_MAXIMUM_THREADS=2
export NUMEXPR_NUM_THREADS=2
export TBB_NUM_THREADS=2

echo "Throttled eval → log ${LOG}"
echo "  config=${CONFIG}"
echo "  bag=${BAG}"
echo "  cores=0,1  nice=19  OMP/Ceres≈2"

# taskset 0,1 = two cores; nice 19 = lowest priority
exec nice -n 19 taskset -c 0,1 \
  roslaunch ba_lins ba_lins_read.launch \
    configfile:="${CONFIG}" \
    bagfile:="${BAG}" \
  2>&1 | tee "${LOG}"
