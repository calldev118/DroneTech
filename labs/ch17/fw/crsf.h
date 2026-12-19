/* crsf.h: RD-1's CRSF receiver driver (Lab 17.2). Plain C99, no hardware:
 * the same file runs in the host tests (test_crsf.c) and on the STM32 (main.c).
 *
 * Frame:  0xC8 | length | type | payload | CRC-8
 *   length = bytes after it (type + payload + CRC), 2..62
 *   CRC-8, polynomial 0xD5, over type and payload (TBS CRSF specification)
 * Types used: 0x16 RC channels (16 x 11 bits in 22 bytes),
 *             0x14 link statistics (10 bytes).
 */
#ifndef CRSF_H
#define CRSF_H
#include <stdint.h>

#define CRSF_SYNC        0xC8u
#define CRSF_MAX_FRAME   64u
#define CRSF_TYPE_RC     0x16u
#define CRSF_TYPE_LINK   0x14u
#define CRSF_CH_MIN      140u     /* 172..1811 is 988..2012 us; 2 % margin      */
#define CRSF_CH_MAX      1844u

typedef enum { CRSF_NONE = 0, CRSF_RC, CRSF_LINK, CRSF_OTHER } crsf_event_t;

typedef struct {
    uint16_t ch[16];              /* raw 11-bit values                           */
} crsf_rc_t;

typedef struct {
    uint8_t rssi1;                /* uplink RSSI, antenna 1 (dBm x -1)           */
    uint8_t rssi2;                /* uplink RSSI, antenna 2 (dBm x -1)           */
    uint8_t lq;                   /* uplink link quality, %                      */
    int8_t  snr;                  /* dB                                          */
    uint8_t power;                /* transmitter power index                     */
} crsf_link_t;

typedef struct {
    uint8_t  buf[CRSF_MAX_FRAME];
    uint32_t n;                   /* bytes waiting in buf                        */
    uint32_t ok;                  /* frames accepted                             */
    uint32_t crc_err;             /* CRC wrong                                   */
    uint32_t len_err;             /* length byte impossible                      */
    uint32_t range_err;           /* CRC right, but a stick value impossible     */
    uint32_t skipped;             /* bytes thrown away                           */
} crsf_parser_t;

void         crsf_init(crsf_parser_t *p);
crsf_event_t crsf_feed(crsf_parser_t *p, uint8_t byte, crsf_rc_t *rc, crsf_link_t *link);
uint8_t      crsf_crc8(const uint8_t *data, uint32_t n);
uint16_t     crsf_to_us(uint16_t v);          /* (v - 992) * 5/8 + 1500          */
#endif
