#!/bin/sh
# ci.sh: RD-2's firmware checks, run before every change is kept (Section 26.7).
# The same stages a GitHub Actions workflow would run (see example-workflow.yml),
# here on the book's own computer:
#   1 host    parser tests (sanitizers, x86 and Arm char rules), Lua syntax and tests
#   2 build   incremental PX4 SITL build with RD-2's external modules
#   3 meta    our module, topic and parameters really made it into the build
#   4 sitl    1-minute smoke flight on the ground: driver reads, watch publishes
# Stops at the first failing stage. Writes labs/ch26/results/ci.json.
set -e
ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
cd "$ROOT"
export PYTHONDONTWRITEBYTECODE=1
PY=tools/sitl/venv/bin/python
BUILD=tools/sitl/run-ch26/px4-build
LOG=tools/sitl/run-ch26/ci.log
: > "$LOG"
STAGES=""

stage() {                      # stage NAME COMMAND...: time it, keep its output
  name=$1; shift
  t0=$(date +%s%N)
  if "$@" >> "$LOG" 2>&1; then r=pass; else r=FAIL; fi
  dt=$(( ($(date +%s%N) - t0) / 1000000 ))
  dt=$(printf '%d.%03d' $((dt / 1000)) $((dt % 1000)))
  printf '%-6s %-5s %6.1f s\n' "$name" "$r" "$dt"
  STAGES="$STAGES{\"stage\": \"$name\", \"result\": \"$r\", \"seconds\": $dt},"
  if [ $r = FAIL ]; then
    echo "[${STAGES%,}]" > labs/ch26/results/ci.json
    echo "see $LOG"; exit 1
  fi
}

meta() {
  grep -q 'labs/ch26/px4/src/rd2_tfmini$' "$BUILD/config_module_list.txt"
  grep -q 'labs/ch26/px4/src/rd2_watch$' "$BUILD/config_module_list.txt"
  test -f "$BUILD/uORB/topics/rd2_watch.h"
  for p in RD2_LIM_HOR RD2_STOP_TAU RD2_STOP_ACC RD2_RNG_TOL RD2_RNG_HMAX; do
    grep -q "\"$p\"" "$BUILD/parameters.json" || { echo "missing $p"; return 1; }
  done
}

stage host  python3 labs/ch26/tests/run_tests.py
stage build labs/ch26/build/build_px4.sh
stage meta  meta
stage sitl  timeout 300 nice -n 10 $PY labs/ch26/sim/px4_lab.py smoke
echo "[${STAGES%,}]" > labs/ch26/results/ci.json
echo "all stages pass"
