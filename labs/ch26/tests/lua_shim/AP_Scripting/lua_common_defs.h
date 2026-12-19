/* Host build of ArduPilot's Lua 5.3.6 (Chapter 26): stands in for the real
 * libraries/AP_Scripting/lua_common_defs.h, which needs the whole AP_HAL. */
#pragma once
#define SCRIPTING_DIRECTORY "."
int lua_get_current_env_ref(void);
const char *lua_get_modules_path(void);
void lua_abort(void) __attribute__((noreturn));
