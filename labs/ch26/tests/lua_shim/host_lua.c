/* rd2lua: a small host runner for ArduPilot's own Lua 5.3.6 (Chapter 26).
 * ArduPilot's lua.c and luac.c are switched off (#if 0), so this is the main().
 *   rd2lua -p a.lua b.lua     compile only: a syntax check for CI
 *   rd2lua test.lua args...   run a host test; arg[0] = test.lua as in plain Lua
 * Scripts see the same libraries as on the drone (base, table, io, string, math)
 * plus four host_ functions for tests:
 *   host_clock()      process CPU time in seconds
 *   host_mem()        bytes in use now, and at most
 *   host_vm_limit(n)  count Lua virtual machine instructions from now on and
 *                     raise "Exceeded CPU time" after n of them, as ArduPilot does
 *                     in each run with SCR_VM_I_COUNT; -1 stops counting
 *   host_icount()     instructions counted so far
 * RD2LUA_HEAP_KB=43 refuses memory past 43 KB, like SCR_HEAP_SIZE on a small board. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "lua.h"
#include "lauxlib.h"
#include "lualib.h"

static size_t used, peak, limit;
static long long icount, run_count, run_limit;

/* ArduPilot gives Lua its own allocator too: a fixed heap of SCR_HEAP_SIZE */
static void *alloc(void *ud, void *ptr, size_t osize, size_t nsize)
{
  (void)ud;
  if (ptr == NULL)
    osize = 0;                         /* osize then holds the object type */
  if (nsize == 0) {
    free(ptr);
    used -= osize;
    return NULL;
  }
  if (limit && used - osize + nsize > limit)
    return NULL;                       /* Lua raises "not enough memory" */
  void *q = realloc(ptr, nsize);
  if (q != NULL) {
    used = used - osize + nsize;
    if (used > peak)
      peak = used;
  }
  return q;
}

static int host_clock(lua_State *L)
{
  struct timespec ts;
  clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
  lua_pushnumber(L, ts.tv_sec + ts.tv_nsec * 1e-9);
  return 1;
}

static int host_mem(lua_State *L)
{
  lua_pushinteger(L, (lua_Integer)used);
  lua_pushinteger(L, (lua_Integer)peak);
  return 2;
}

static void count_hook(lua_State *L, lua_Debug *ar)
{
  (void)ar;
  icount++;                            /* called once per VM instruction */
  if (run_limit > 0 && ++run_count > run_limit) {
    run_limit = 0;                     /* raise once; the test's pcall catches it */
    luaL_error(L, "Exceeded CPU time");
  }
}

static int host_icount(lua_State *L)
{
  lua_pushinteger(L, (lua_Integer)icount);
  return 1;
}

static int host_vm_limit(lua_State *L)
{
  run_limit = luaL_checkinteger(L, 1);
  run_count = 0;
  if (run_limit < 0)
    lua_sethook(L, NULL, 0, 0);
  else
    lua_sethook(L, count_hook, LUA_MASKCOUNT, 1);
  return 0;
}

int main(int argc, char **argv)
{
  if (argc < 2) {
    fprintf(stderr, "usage: rd2lua [-p] file.lua ...\n");
    return 2;
  }
  const char *kb = getenv("RD2LUA_HEAP_KB");
  limit = kb ? (size_t)atoi(kb) * 1024 : 0;
  lua_State *L = lua_newstate(alloc, NULL);
  luaL_openlibs(L);
  /* string methods (s:sub, s:byte), set up as in lua_scripts::run_engine() */
  lua_pushliteral(L, "");
  lua_createtable(L, 0, 1);
  luaopen_string(L);
  lua_setfield(L, -2, "__index");
  lua_setmetatable(L, -2);
  lua_pop(L, 1);
  if (strcmp(argv[1], "-p") == 0) {
    int bad = 0;
    for (int i = 2; i < argc; i++) {
      if (luaL_loadfile(L, argv[i]) != LUA_OK) {
        fprintf(stderr, "%s\n", lua_tostring(L, -1));
        bad++;
      }
      lua_settop(L, 0);
    }
    lua_close(L);
    return bad ? 1 : 0;
  }
  lua_register(L, "host_clock", host_clock);
  lua_register(L, "host_mem", host_mem);
  lua_register(L, "host_icount", host_icount);
  lua_register(L, "host_vm_limit", host_vm_limit);
  lua_newtable(L);
  for (int i = 1; i < argc; i++) {
    lua_pushstring(L, argv[i]);
    lua_rawseti(L, -2, i - 1);
  }
  lua_setglobal(L, "arg");
  int st = luaL_dofile(L, argv[1]);
  if (st != LUA_OK)
    fprintf(stderr, "%s\n", lua_tostring(L, -1));
  lua_close(L);
  return st == LUA_OK ? 0 : 1;
}
