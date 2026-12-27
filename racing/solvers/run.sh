#!/usr/bin/env bash
# Start in WSL Ubuntu. Only generated build output goes into the workspace.
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
repo="$(cd "$here/../.." && pwd -P)"
source "${OCL_WS:-$repo/../../Optimal-Control-Lab-Workspace}/handoff/env.sh"
dir="$OCL_WS/controllers/solvers"
out="$repo/results/solvers"
mkdir -p "$dir/build" "$out"
if [[ "${1:-}" == install ]]; then
    "$PYTHON" -m pip install --target "$dir/deps" --no-deps --only-binary=:all: casadi==3.7.2
    exit 0
fi
export PYTHONPATH="$dir/deps:$dir/build:$OCL_WS/controllers/advanced/build:$repo/racing/advanced:$repo/racing/lesson21:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
if [[ "${1:-}" != measure ]]; then
    cd "$dir/build"
    "$PYTHON" "$here/generate.py"
    if [[ "${1:-}" == generate ]]; then exit 0; fi
    cmake -S "$here" -B . -G Ninja -DCMAKE_BUILD_TYPE=Release -DPython_EXECUTABLE="$PYTHON"
    cmake --build . --parallel 3
    "$PYTHON" "$here/check.py" "$out"
    if [[ "${1:-}" == build ]]; then exit 0; fi
fi
cd "$F1_ROOT"
"$PYTHON" "$here/race.py" "$out" "${1:-all}"
