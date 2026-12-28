#!/usr/bin/env bash
# From MATLAB first: lab.racing.export_planning()
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
repo="$(cd "$here/../.." && pwd -P)"
source "${OCL_WS:-$repo/../../Optimal-Control-Lab-Workspace}/handoff/env.sh"
build="$OCL_WS/controllers/lesson25/build"
cmake -S "$repo/racing/lesson21" -B "$build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DPython_EXECUTABLE="$PYTHON" -DWITH_TRACKING=ON
cmake --build "$build" --parallel 4
ctest --test-dir "$build" --output-on-failure
export PYTHONPATH="$build:$repo/racing/lesson21:$repo/racing/lesson25:$PYTHONPATH"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export XLA_FLAGS="--xla_cpu_multi_thread_eigen=false"
cd "$F1_ROOT"
taskset -c "${OCL_ACCEPT_CPUS:-0-3}" "$PYTHON" "$here/drive.py" "$repo" "${1:-all}"
