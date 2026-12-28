#!/usr/bin/env bash
# Run in WSL after bash racing/advanced/run.sh build.
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
repo="$(cd "$here/../.." && pwd -P)"
source "${OCL_WS:-$repo/../../Optimal-Control-Lab-Workspace}/handoff/env.sh"
build="$OCL_WS/controllers/advanced/build"
if ! compgen -G "$build/ocl_race*.so" >/dev/null || ! compgen -G "$build/ocl_pid21*.so" >/dev/null; then
    echo "Build the Chapter 2 bindings first: bash racing/advanced/run.sh build" >&2
    exit 1
fi
export PYTHONPATH="$here/../acceptance:$here/../advanced:$here/../lesson21:$build:$PYTHONPATH"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export XLA_FLAGS="--xla_cpu_multi_thread_eigen=false"
cd "$F1_ROOT"
taskset -c "${OCL_ACCEPT_CPUS:-0-3}" "$PYTHON" "$here/record.py" "$repo/results/sensing"
