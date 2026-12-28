#!/usr/bin/env bash
# For lines/detours first run lab.racing.export_planning() in MATLAB.
# For traffic start this process first, then run the MATLAB trials.
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
repo="$(cd "$here/../.." && pwd -P)"
source "${OCL_WS:-$repo/../../Optimal-Control-Lab-Workspace}/handoff/env.sh"
build="$OCL_WS/controllers/lesson25/build"
entry=drive.py
if [[ "${1:-}" == traffic ]]; then
    entry=traffic.py
    # experiment.make_world imports the 2.1 module. Reuse the existing
    # build when available. This plant does not call the C++ tracker.
    if ! compgen -G "$build/ocl_pid21*.so" >/dev/null; then
        build="$repo/results/traffic/build"
        cmake -S "$repo/racing/lesson21" -B "$build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
            -DPython_EXECUTABLE="$PYTHON"
        cmake --build "$build" --target ocl_pid21 --parallel 4
    fi
else
    cmake -S "$repo/racing/lesson21" -B "$build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DPython_EXECUTABLE="$PYTHON" -DWITH_TRACKING=ON
    cmake --build "$build" --parallel 4
    ctest --test-dir "$build" --output-on-failure
fi
export PYTHONPATH="$build:$repo/racing/lesson21:$repo/racing/lesson25:$PYTHONPATH"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export XLA_FLAGS="--xla_cpu_multi_thread_eigen=false"
cd "$F1_ROOT"
taskset -c "${OCL_ACCEPT_CPUS:-0-3}" "$PYTHON" "$here/$entry" "$repo" "${1:-all}"
