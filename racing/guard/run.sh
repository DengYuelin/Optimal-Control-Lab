#!/usr/bin/env bash
# Run from the repository root. Build artifacts stay out of the course tree.
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
root="$(cd "$here/../.." && pwd -P)"
source "${OCL_WS:-$root/../../Optimal-Control-Lab-Workspace}/handoff/env.sh"
build="$OCL_WS/controllers/guard/build"
advanced="$OCL_WS/controllers/advanced/build"
if ! compgen -G "$advanced/ocl_race*.so" >/dev/null; then bash "$here/../advanced/run.sh" build; fi
cmake -S "$here" -B "$build" -G Ninja -DCMAKE_BUILD_TYPE=Release -DPython_EXECUTABLE="$PYTHON"
cmake --build "$build" --parallel 3
ctest --test-dir "$build" --output-on-failure
if [[ "${1:-}" == build ]]; then exit 0; fi
export PYTHONPATH="$build:$advanced:$here:$here/../advanced:$here/../lesson21:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
cd "$F1_ROOT"
out="$root/results/guard"
mkdir -p "$out"
if [[ "${1:-}" == replay ]]; then exec "$PYTHON" "$here/replay_guard.py" "$out"; fi
if [[ "${1:-}" == train ]]; then exec "$PYTHON" "$here/teacher.py" "$out"; fi
exec "$PYTHON" "$here/guard_ini.py" "$out" "${1:-all}"
