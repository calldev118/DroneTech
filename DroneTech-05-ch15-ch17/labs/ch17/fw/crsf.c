/* crsf.c: RD-1's CRSF receiver driver (Lab 17.2). See crsf.h.
 *
 * crsf_feed() takes one byte at a time, as the UART delivers them. It keeps
 * the bytes of the frame it is building; when a check fails it throws away
 * only the first byte and looks again, so that a good frame hiding behind a
 * bad one is not lost (resynchronisation). Every rejected byte is counted.
 */
#include <stdbool.h>
#include "crsf.h"

void crsf_init(crsf_parser_t *p)
{
    uint8_t *b = (uint8_t *)p;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(*p); i++) {
        b[i] = 0u;
    }
}

uint8_t crsf_crc8(const uint8_t *data, uint32_t n)
{
    uint32_t crc = 0u;                             /* 8 bits used */
    for (uint32_t i = 0u; i < n; i++) {
        crc ^= (uint32_t)data[i];
        for (uint32_t k = 0u; k < 8u; k++) {
            crc = ((crc & 0x80u) != 0u) ? (((crc << 1) ^ 0xD5u) & 0xFFu) : ((crc << 1) & 0xFFu);
        }
    }
    return (uint8_t)crc;
}

uint16_t crsf_to_us(uint16_t v)
{
    return (uint16_t)((((uint32_t)v * 5u) / 8u) + 880u);   /* as ArduPilot */
}

static void drop(crsf_parser_t *p, uint32_t count)          /* remove from front */
{
    for (uint32_t i = count; i < p->n; i++) {
        p->buf[i - count] = p->buf[i];
    }
    p->n -= count;
}

static crsf_event_t decode(const uint8_t *type_and_payload, uint32_t len,
                           crsf_parser_t *p, crsf_rc_t *rc, crsf_link_t *link)
{
    const uint8_t *d = &type_and_payload[1];
    crsf_event_t ev = CRSF_OTHER;                      /* other types: not used */

    if ((type_and_payload[0] == CRSF_TYPE_RC) && (len == 23u)) {
        uint32_t acc = 0u;
        uint32_t bits = 0u;
        uint32_t k = 0u;
        uint16_t ch[16];
        bool plausible = true;
        for (uint32_t i = 0u; i < 22u; i++) {          /* 11-bit values, LSB first */
            acc |= (uint32_t)d[i] << bits;
            bits += 8u;
            if (bits >= 11u) {
                ch[k] = (uint16_t)(acc & 0x7FFu);
                k++;
                acc >>= 11;
                bits -= 11u;
            }
        }
        for (k = 0u; k < 4u; k++) {                    /* sticks must be plausible */
            if ((ch[k] < CRSF_CH_MIN) || (ch[k] > CRSF_CH_MAX)) {
                plausible = false;
            }
        }
        if (plausible) {
            for (k = 0u; k < 16u; k++) {
                rc->ch[k] = ch[k];
            }
            ev = CRSF_RC;
        } else {
            p->range_err++;
            ev = CRSF_NONE;
        }
    } else if ((type_and_payload[0] == CRSF_TYPE_LINK) && (len == 11u)) {
        link->rssi1 = d[0];
        link->rssi2 = d[1];
        link->lq = d[2];
        link->snr = (int8_t)d[3];
        link->power = d[6];
        ev = CRSF_LINK;
    } else {
        /* a frame type RD-1 does not use: accepted and ignored */
    }
    return ev;
}

crsf_event_t crsf_feed(crsf_parser_t *p, uint8_t byte, crsf_rc_t *rc, crsf_link_t *link)
{
    crsf_event_t ev = CRSF_NONE;
    bool done = false;

    if (p->n >= CRSF_MAX_FRAME) {                       /* cannot happen; be safe */
        drop(p, 1u);
        p->skipped++;
    }
    p->buf[p->n] = byte;
    p->n++;
    while (!done) {
        if (p->n == 0u) {
            done = true;
        } else if (p->buf[0] != CRSF_SYNC) {            /* not a frame start      */
            drop(p, 1u);
            p->skipped++;
        } else if (p->n < 2u) {
            done = true;
        } else {
            uint32_t len = p->buf[1];
            if ((len < 2u) || (len > 62u)) {
                p->len_err++;
                drop(p, 1u);
                p->skipped++;
            } else if (p->n < (len + 2u)) {
                done = true;                            /* wait for more bytes    */
            } else if (crsf_crc8(&p->buf[2], len - 1u) != p->buf[len + 1u]) {
                p->crc_err++;
                drop(p, 1u);
                p->skipped++;
            } else {
                ev = decode(&p->buf[2], len - 1u, p, rc, link);
                drop(p, len + 2u);
                if (ev != CRSF_NONE) {
                    p->ok++;
                }
                done = true;
            }
        }
    }
    return ev;
}
