#!/usr/bin/env bash
# Reuse the 2.20 simulator and bindings. The new driver itself is standalone.
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
repo="$(cd "$here/../.." && pwd -P)"
source "${OCL_WS:-$repo/../../Optimal-Control-Lab-Workspace}/handoff/env.sh"
build="$OCL_WS/controllers/advanced/build"
driver="$OCL_WS/controllers/explore"
mkdir -p "$driver"
g++ -O3 -std=c++17 -Wall -Wextra -Werror -shared -fPIC "$here/driver.cpp" -o "$driver/explore.so"
export PYTHONPATH="$repo/racing/advanced:$repo/racing/lesson21:$repo/racing/planning:$build:$PYTHONPATH"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export XLA_FLAGS="--xla_cpu_multi_thread_eigen=false"
cd "$F1_ROOT"
if [[ "${1:-}" == mission ]]; then
    exec taskset -c "${OCL_ACCEPT_CPUS:-0-3}" "$PYTHON" "$here/mission.py" "$driver/explore.so"
fi
taskset -c "${OCL_ACCEPT_CPUS:-0-3}" "$PYTHON" "$here/collect.py" "$driver/explore.so" "$repo/results/explore"
