#!/usr/bin/env bash
# Usage from the repository: bash racing/lesson25/run.sh
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
repo="$(cd "$here/../.." && pwd -P)"
ws="${OCL_WS:-$repo/../../Optimal-Control-Lab-Workspace}"
source "$ws/handoff/env.sh"
build="$OCL_WS/controllers/lesson25/build"
cmake -S "$repo/racing/lesson21" -B "$build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DPython_EXECUTABLE="$PYTHON" -DWITH_TRACKING=ON
cmake --build "$build" --parallel 4
ctest --test-dir "$build" --output-on-failure
export PYTHONPATH="$build:$repo/racing/lesson21:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
cd "$F1_ROOT"
"$PYTHON" "$here/noise.py" "$repo/results/lesson-2.5"
