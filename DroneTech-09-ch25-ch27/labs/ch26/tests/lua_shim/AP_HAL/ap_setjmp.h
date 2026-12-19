/* Host build (Chapter 26): ArduPilot's plain-setjmp branch of AP_HAL/ap_setjmp.h. */
#pragma once
#include <setjmp.h>
#define ap_setjmp(env) (setjmp(env))
#define ap_longjmp(env, val) (longjmp(env, val))
typedef jmp_buf ap_jmp_buf;
