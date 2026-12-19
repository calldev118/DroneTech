/* flash.h: what the parameter store needs from a flash driver (Lab 16.2).
 * On the PC, flash_sim.c provides it; on the STM32 a small driver would
 * unlock FLASH_CR, erase sectors and program words (RM0090 section 3.6). */
#ifndef FLASH_H
#define FLASH_H
#include <stdint.h>

#define SECTOR_SIZE 2048u                 /* small, so compaction happens often */
#define N_SECTORS   2u

extern uint8_t flash_mem[N_SECTORS * SECTOR_SIZE];   /* read like memory */
void flash_erase(uint32_t sector);                    /* every byte 0xFF  */
void flash_program(uint32_t addr, const void *data, uint32_t len);  /* AND */
#endif
