#!/usr/bin/env bash
# Usage: run_ambench_regression.sh [TRIALS] [RUN_SECONDS] [OUTPUT_BASE]
# Env: AM_BENCH_TASKS, AM_BENCH_CONFIG, AM_BENCH_TARGET_SOURCE=privileged|vision

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
TRIALS="${1:-1}"
RUN_SECONDS="${2:-45}"
OUTPUT_BASE="${3:-/tmp/ambench_regression/$(date +%Y%m%d_%H%M%S)}"
TASKS="${AM_BENCH_TASKS:-press_button pull_lever push_slider}"
CONFIG="${AM_BENCH_CONFIG:-$REPO_ROOT/bringup/config/grasp_ambench.yaml}"
TARGET_SOURCE="${AM_BENCH_TARGET_SOURCE:-privileged}"

if [ -f /opt/ros/humble/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
fi
if [ -f "$REPO_ROOT/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$REPO_ROOT/install/setup.bash"
fi

mkdir -p "$OUTPUT_BASE"
status=0

for task in $TASKS; do
    echo "===== AM-Bench $task ====="
    outputDir="$OUTPUT_BASE/$task"
    recent="$outputDir/recent"
    rm -rf "$outputDir"
    mkdir -p "$outputDir"
    /usr/bin/python3 "$SCRIPT_DIR/run_regression.py" \
        --plant ambench \
        --task "$task" \
        --target-source "$TARGET_SOURCE" \
        --config "$CONFIG" \
        --trials "$TRIALS" \
        --run-seconds "$RUN_SECONDS" \
        --output-dir "$recent"
    rc=$?
    if [ $rc -ne 0 ]; then
        status=1
        echo "AM-Bench $task failed with exit code $rc"
    fi
done

/usr/bin/python3 - "$OUTPUT_BASE" $TASKS <<'PY'
import json
import sys
from pathlib import Path

base = Path(sys.argv[1])
failed = False
print("\n===== AM-Bench summary =====")
for task in sys.argv[2:]:
    candidates = sorted((base / task).rglob("summary.json"))
    if not candidates:
        print("%-14s missing summary" % task)
        failed = True
        continue
    summary = json.loads(candidates[-1].read_text(encoding="utf-8"))
    taskSuccess = summary.get("task_success")
    count = summary.get("task_success_count")
    trials = summary.get("trials")
    criteria = summary.get("task_criteria", {})
    print("%-14s success=%s (%s/%s) criteria=%s" % (
        task, taskSuccess, count, trials, criteria))
    if taskSuccess is not True:
        failed = True
sys.exit(1 if failed else 0)
PY
summaryStatus=$?
if [ $summaryStatus -ne 0 ]; then
    status=1
fi
exit $status