#!/usr/bin/env bash
# Usage from any directory: bash path/to/racing/lesson21/run.sh [replay|compare|exchange|timing|dynamics|tracking]
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
repo="$(cd "$here/../.." && pwd -P)"
ws="${OCL_WS:-$repo/../../Optimal-Control-Lab-Workspace}"
source "$ws/handoff/env.sh"
build="$OCL_WS/controllers/lesson21/build"
out="${OCL_PID_OUT:-$repo/results/lesson-2.1}"
dynamics=OFF
if [[ "${1:-}" == dynamics ]]; then dynamics=ON; fi
tracking=OFF
if [[ "${1:-}" == tracking ]]; then tracking=ON; fi
cmake -S "$here" -B "$build" -G Ninja -DCMAKE_BUILD_TYPE=Release -DPython_EXECUTABLE="$PYTHON" \
    -DWITH_DYNAMICS="$dynamics" -DWITH_TRACKING="$tracking"
cmake --build "$build" --parallel 4
ctest --test-dir "$build" --output-on-failure
export PYTHONPATH="$build:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
cd "$F1_ROOT"
if [[ "${1:-}" == exchange ]]; then
    export PYTHONPATH="$here:$PYTHONPATH"
    "$PYTHON" "$here/../lesson22/exchange.py" "$out"
elif [[ "${1:-}" == timing ]]; then
    export PYTHONPATH="$here:$PYTHONPATH"
    "$PYTHON" "$here/../lesson22/timing.py" "$repo/results/lesson-2.2"
elif [[ "${1:-}" == dynamics ]]; then
    export PYTHONPATH="$here:$PYTHONPATH"
    "$PYTHON" "$here/../lesson23/pulses.py" "$repo/results/lesson-2.3"
elif [[ "${1:-}" == tracking ]]; then
    export PYTHONPATH="$here:$PYTHONPATH"
    "$PYTHON" "$here/../lesson24/tracking.py" "$repo/results/lesson-2.4"
else
    "$PYTHON" "$here/experiment.py" "${1:-replay}" "$out"
fi
