#!/usr/bin/env bash
# From the repository root, e.g. bash racing/lesson215/run.sh train
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
repo="$(cd "$here/../.." && pwd -P)"
ws="${OCL_WS:-$repo/../../Optimal-Control-Lab-Workspace}"
source "$ws/handoff/env.sh"
build="$OCL_WS/controllers/lesson215/build"
mkdir -p "$build"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export XLA_FLAGS="--xla_cpu_multi_thread_eigen=false"
export PYTHONPATH="$here:$PYTHONPATH"
cd "$repo"
mode="${1:-train}"
shift || true
case "$mode" in
    train|practice|adapt) taskset -c "${SAC_CORES:-0-3}" "$PYTHON" "$here/$mode.py" "$@" ;;
    verify)
        c++ -O3 -std=c++17 -Wall -Wextra -pedantic "$here/check.cpp" -o "$build/check"
        taskset -c "${SAC_CORES:-0-3}" "$PYTHON" "$here/verify.py" "$build/check" "$@" ;;
    *) echo "Usage: $0 [train|practice|adapt|verify] [options]" >&2; exit 1 ;;
esac
