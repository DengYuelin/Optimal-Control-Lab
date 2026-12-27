#!/usr/bin/env bash
# WSL from the repository root. No result overwrites the bundled reference.
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
repo="$(cd "$here/../.." && pwd -P)"
source "${OCL_WS:-$repo/../../Optimal-Control-Lab-Workspace}/handoff/env.sh"
build="$OCL_WS/controllers/acceptance/build"
out="$repo/results/acceptance"
mkdir -p "$build" "$out"
export PYTHONPATH="$here:$repo/racing/lesson215:$repo/racing/lesson21:$repo/racing/advanced:$OCL_WS/controllers/advanced/build:$repo/racing/guard:$OCL_WS/controllers/guard/build:$PYTHONPATH"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export XLA_FLAGS="--xla_cpu_multi_thread_eigen=false"
run() { taskset -c "${OCL_ACCEPT_CPUS:-0-3}" "$PYTHON" "$@"; }
cd "$F1_ROOT"
mode="${1:-all}"
case "$mode" in
    train|transfer|blind|audit|regression|all) ;;
    *) echo 'Usage: bash racing/acceptance/run.sh train|transfer|blind|audit|regression|all' >&2; exit 2 ;;
esac
if [[ "$mode" == train || "$mode" == all ]]; then
    c++ -O3 -std=c++17 -Wall -Wextra -pedantic "$repo/racing/lesson215/check.cpp" -o "$build/check"
    run "$here/domains.py" "$out" "$build/check" | tee "$out/train.log"
fi
for phase in transfer blind audit regression; do
    if [[ "$mode" == "$phase" || "$mode" == all ]]; then
        run "$here/drive.py" "$out" "$phase" | tee "$out/$phase.log"
    fi
done
