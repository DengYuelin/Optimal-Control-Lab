#!/usr/bin/env bash
# In WSL, run from anywhere. Build artifacts remain in the simulator workspace.
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
repo="$(cd "$here/../.." && pwd -P)"
source "${OCL_WS:-$repo/../../Optimal-Control-Lab-Workspace}/handoff/env.sh"
build="$OCL_WS/controllers/advanced/build"
out="$repo/results/advanced"
cmake -S "$here" -B "$build" -G Ninja -DCMAKE_BUILD_TYPE=Release -DPython_EXECUTABLE="$PYTHON"
cmake --build "$build" --parallel 4
ctest --test-dir "$build" --output-on-failure
export PYTHONPATH="$build:$here:$here/../lesson21:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
cd "$F1_ROOT"
if [[ "${1:-}" == build ]]; then exit 0; fi
if [[ -x "$build/check29" ]] && [[ -f "$out/map.csv" ]]; then
    "$build/check29" "$out/map.csv" "$out/normal.csv" .75
    "$build/check29" "$out/map.csv" "$out/low.csv" .44
fi
"$PYTHON" "$here/benchmark.py" "$out" "${1:-all}"
