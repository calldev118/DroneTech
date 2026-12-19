/* The three functions ArduPilot's Lua expects from AP_Scripting, for the host. */
#include <stdlib.h>
#include "lua.h"
int lua_get_current_env_ref(void) { return LUA_RIDX_GLOBALS; }
const char *lua_get_modules_path(void) { return "./?.lua"; }
void lua_abort(void) { abort(); }
