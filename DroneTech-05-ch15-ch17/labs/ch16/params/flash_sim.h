/* flash_sim.h: a pretend NOR flash for testing on a PC (Lab 16.2).
 * Erase sets every byte of a sector to 0xFF; programming can only clear bits
 * (new = old AND data), as on the STM32F4. A "power cut" can be armed: after
 * a given number of operations the next one stops half-way and the test
 * jumps back to its "reboot" point. */
#ifndef FLASH_SIM_H
#define FLASH_SIM_H
#include <setjmp.h>
#include "flash.h"

extern uint32_t flash_ops, flash_erases[N_SECTORS];
extern jmp_buf power_cut;

void flash_reset_counts(void);
void flash_arm_cut(uint32_t after_ops, uint32_t seed);   /* 0: never */
#endif
