#!/bin/sh
# Build ArduPilot's own Lua 5.3.6 (libraries/AP_Scripting/lua) for this computer:
# rd2lua runs host tests of RD-2's scripts; rd2lua -p checks their syntax in CI.
# ArduPilot's own lua.c and luac.c are switched off (#if 0), so the main() is ours.
# The ArduPilot tree is only read; output goes to tools/sitl/run-ch26/lua.
set -e
ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
SRC=$ROOT/tools/sitl/ardupilot/libraries/AP_Scripting/lua/src
OUT=$ROOT/tools/sitl/run-ch26/lua
SHIM=$ROOT/labs/ch26/tests/lua_shim
mkdir -p "$OUT/obj"
for f in "$SRC"/*.c "$SHIM/shim.c" "$SHIM/host_lua.c"; do
  o=$OUT/obj/$(basename "$f" .c).o
  [ "$o" -nt "$f" ] || nice -n 15 gcc -O2 -std=gnu99 -DLUA_USE_POSIX -DARDUPILOT_BUILD \
      -I"$SHIM" -I"$SRC" -c "$f" -o "$o"
done
cd "$OUT/obj"
LIB=$(ls *.o | grep -v -e '^lua\.o$' -e '^luac\.o$' -e '^host_lua\.o$')
gcc -o "$OUT/rd2lua" host_lua.o $LIB -lm
echo "built $OUT/rd2lua"
