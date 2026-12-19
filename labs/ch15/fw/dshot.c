/* dshot.c: DShot frames and the timer's DMA buffer (Chapter 13 explains DShot).
 *
 * A frame is 11 bits of value (0 stop, 1-47 commands, 48-2047 throttle), one
 * telemetry-request bit and a 4-bit checksum, sent MSB first. Each bit is one
 * period of a PWM timer: a long high time is a 1, a short one a 0. The timer's
 * DMA "burst" writes four compare registers (one per motor) every period, so
 * the buffer is interleaved: slot 0 of motors 1-4, then slot 1, ...
 */
#include "dshot.h"

uint16_t dshot_frame(uint16_t value, int telemetry)
{
    uint16_t v = (uint16_t)((value << 1) | (telemetry ? 1u : 0u));
    uint16_t crc = (v ^ (v >> 4) ^ (v >> 8)) & 0x0Fu;
    return (uint16_t)((v << 4) | crc);
}

void dshot_fill(uint16_t buf[DSHOT_SLOTS * MOTORS], const uint16_t value[MOTORS],
                uint16_t t0h, uint16_t t1h)
{
    for (int m = 0; m < MOTORS; m++) {
        uint16_t f = dshot_frame(value[m], 0);
        for (int b = 0; b < DSHOT_BITS; b++)             /* MSB first */
            buf[b * MOTORS + m] = (f & (0x8000u >> b)) ? t1h : t0h;
        buf[16 * MOTORS + m] = 0;                        /* rest slots */
        buf[17 * MOTORS + m] = 0;
    }
}
