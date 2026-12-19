/* param_store.h: power-safe parameter storage in two flash sectors (Lab 16.2).
 *
 * Each change is appended as an 8-byte record (key, CRC, value) to the active
 * sector; nothing is erased on a normal save. When the sector is full, the
 * newest value of every key is copied to the other sector, which then becomes
 * active. A sector header says what state each sector is in, and every state
 * change only clears bits, so a power cut at any moment leaves either the old
 * or the new value of a parameter, never garbage. The same idea as ArduPilot's
 * AP_FlashStorage, much smaller. */
#ifndef PARAM_STORE_H
#define PARAM_STORE_H
#include <stdint.h>

#define MAX_PARAMS 64u

int   ps_init(void);                      /* scan flash; 0 ok, 1 formatted    */
int   ps_get(uint16_t key, float *value); /* 1 if the key has a value         */
int   ps_set(uint16_t key, float value);  /* 0 ok, -1 table full              */
uint32_t ps_active_sector(void);
uint32_t ps_records_used(void);
uint16_t crc16_ccitt(const uint8_t *p, uint32_t n);
#endif
