#ifndef DSHOT_H
#define DSHOT_H
#include <stdint.h>
#define DSHOT_BITS   16
#define DSHOT_SLOTS  18          /* 16 bits + 2 empty slots: the line rests low */
#define MOTORS        4
uint16_t dshot_frame(uint16_t value, int telemetry);
void dshot_fill(uint16_t buf[DSHOT_SLOTS * MOTORS], const uint16_t value[MOTORS],
                uint16_t t0h, uint16_t t1h);
#endif
