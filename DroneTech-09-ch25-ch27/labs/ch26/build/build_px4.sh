#!/bin/bash
# Build PX4 v1.18 for SITL (SIH) with RD-2's own modules from labs/ch26/px4 (Lab 26.1).
# The build goes to tools/sitl/run-ch26/px4-build, outside PX4's source tree, so the
# Chapter 3 build in PX4-Autopilot/build is left alone. JOBS=2 by default (shared server).
set -e
BOOK=$(cd "$(dirname "$0")/../../.."; pwd)
PX4=$BOOK/tools/sitl/PX4-Autopilot
OUT=$BOOK/tools/sitl/run-ch26/px4-build
export PATH=$BOOK/tools/sitl/venv/bin:$PATH        # PX4's Python generators (Chapter 3)
if [ ! -f "$OUT/build.ninja" ]; then
  cmake -S "$PX4" -B "$OUT" -G Ninja -DCONFIG=px4_sitl_sih \
        -DCMAKE_BUILD_TYPE=RelWithDebInfo \
        -DEXTERNAL_MODULES_LOCATION="$BOOK/labs/ch26/px4"
fi
nice -n 15 ninja -C "$OUT" -j "${JOBS:-2}" "$@"
