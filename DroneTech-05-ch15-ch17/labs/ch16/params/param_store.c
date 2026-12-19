/* param_store.c: power-safe parameter storage in two flash sectors (Lab 16.2).
 * Written to pass cppcheck's MISRA C:2012 checks; see the deviations at the
 * end of labs/ch16/README.md. */
#include <stdbool.h>
#include <string.h>
#include "param_store.h"
#include "flash.h"

/* Sector states. Erased flash reads 0xFFFFFFFF; each later state only clears
 * bits, so it can be written over the earlier one without an erase. */
#define ST_RECEIVING 0xFFFFFF00u          /* being filled by a compaction     */
#define ST_ACTIVE    0xFFFF0000u          /* the one to read and append to    */
#define ST_OLD       0x00000000u          /* superseded, may be erased        */

typedef struct {
    uint32_t state;
    uint32_t seq;                         /* which copy is newer              */
    uint32_t seq_inv;                     /* ~seq: a half-erased header fails */
    uint32_t spare;
} header_t;                               /* 16 bytes                         */

typedef struct {
    uint16_t key;
    uint16_t crc;                         /* CRC-16 of key and value          */
    float    value;
} record_t;                               /* 8 bytes                          */

#define FIRST_REC ((uint32_t)sizeof(header_t))
#define REC_SIZE  ((uint32_t)sizeof(record_t))
#define N_RECS    ((SECTOR_SIZE - FIRST_REC) / REC_SIZE)
#define KEY_BLANK 0xFFFFu

typedef struct {
    uint16_t key;
    float    value;
} entry_t;

static entry_t  table[MAX_PARAMS];        /* RAM copy of every parameter      */
static uint32_t n_keys;
static uint32_t active;                   /* sector in use: 0 or 1            */
static uint32_t next_slot;                /* first free record in it          */
static uint32_t seq;

uint16_t crc16_ccitt(const uint8_t *p, uint32_t n)       /* poly 0x1021 */
{
    uint32_t crc = 0xFFFFu;
    for (uint32_t i = 0u; i < n; i++) {
        crc ^= (uint32_t)p[i] << 8;
        for (uint32_t b = 0u; b < 8u; b++) {
            crc = ((crc & 0x8000u) != 0u) ? ((crc << 1) ^ 0x1021u) : (crc << 1);
        }
    }
    return (uint16_t)(crc & 0xFFFFu);
}

static uint32_t base(uint32_t s) { return s * SECTOR_SIZE; }

static header_t head(uint32_t s)
{
    header_t h;
    (void)memcpy(&h, &flash_mem[base(s)], sizeof h);
    return h;
}

static record_t rec(uint32_t s, uint32_t i)
{
    record_t r;
    (void)memcpy(&r, &flash_mem[base(s) + FIRST_REC + (i * REC_SIZE)], sizeof r);
    return r;
}

static uint16_t rec_crc(uint16_t key, float value)
{
    uint8_t b[6];
    b[0] = (uint8_t)(key & 0xFFu);
    b[1] = (uint8_t)(key >> 8);
    (void)memcpy(&b[2], &value, sizeof value);
    return crc16_ccitt(b, 6u);
}

static bool is_blank(uint32_t s, uint32_t i)
{
    const uint8_t *p = &flash_mem[base(s) + FIRST_REC + (i * REC_SIZE)];
    bool blank = true;
    for (uint32_t k = 0u; k < REC_SIZE; k++) {
        if (p[k] != 0xFFu) {
            blank = false;
        }
    }
    return blank;
}

static bool header_active(header_t h)
{
    return (h.state == ST_ACTIVE) && (h.seq_inv == ~h.seq);
}

static void set_state(uint32_t s, uint32_t state)
{
    flash_program(base(s), &state, (uint32_t)sizeof state);
}

static int32_t find(uint16_t key)
{
    int32_t found = -1;
    for (uint32_t i = 0u; i < n_keys; i++) {
        if (table[i].key == key) {
            found = (int32_t)i;
        }
    }
    return found;
}

static void table_put(uint16_t key, float value)
{
    int32_t i = find(key);
    if ((i < 0) && (n_keys < MAX_PARAMS)) {
        i = (int32_t)n_keys;
        n_keys++;
        table[i].key = key;
    }
    if (i >= 0) {
        table[i].value = value;
    }
}

static void load(uint32_t s)               /* newest valid record per key wins */
{
    bool end = false;
    n_keys = 0u;
    next_slot = N_RECS;
    for (uint32_t i = 0u; (i < N_RECS) && !end; i++) {
        if (is_blank(s, i)) {
            next_slot = i;                 /* end of the log                 */
            end = true;
        } else {
            record_t r = rec(s, i);
            if ((r.key != KEY_BLANK) && (r.crc == rec_crc(r.key, r.value))) {
                table_put(r.key, r.value); /* a torn record fails the CRC    */
            }
        }
    }
}

static void start_sector(uint32_t s, uint32_t new_seq)
{
    header_t h = { ST_RECEIVING, new_seq, ~new_seq, 0xFFFFFFFFu };
    flash_erase(s);
    flash_program(base(s), &h, (uint32_t)sizeof h);
}

static void append(uint32_t s, uint32_t slot, uint16_t key, float value)
{
    record_t r = { key, rec_crc(key, value), value };
    flash_program(base(s) + FIRST_REC + (slot * REC_SIZE), &r, REC_SIZE);
}

static void compact(void)                  /* copy the newest values across  */
{
    uint32_t other = 1u - active;
    seq++;
    start_sector(other, seq);
    for (uint32_t i = 0u; i < n_keys; i++) {
        append(other, i, table[i].key, table[i].value);
    }
    set_state(other, ST_ACTIVE);           /* the copy is complete           */
    set_state(active, ST_OLD);             /* only now give up the old one   */
    active = other;
    next_slot = n_keys;
}

int ps_init(void)
{
    int result = 0;
    header_t h0 = head(0u);
    header_t h1 = head(1u);
    bool a0 = header_active(h0);
    bool a1 = header_active(h1);
    if (a0 && a1) {                        /* cut after the new copy was done */
        active = (h1.seq > h0.seq) ? 1u : 0u;
        set_state(1u - active, ST_OLD);
    } else if (a0 || a1) {
        active = a0 ? 0u : 1u;             /* a half-made copy is abandoned   */
    } else {                               /* nothing valid: start afresh     */
        seq = 1u;
        start_sector(0u, seq);
        set_state(0u, ST_ACTIVE);
        active = 0u;
        result = 1;
    }
    seq = head(active).seq;
    load(active);
    return result;
}

int ps_get(uint16_t key, float *value)
{
    int32_t i = find(key);
    int have = 0;
    if (i >= 0) {
        *value = table[i].value;
        have = 1;
    }
    return have;
}

int ps_set(uint16_t key, float value)
{
    int32_t i = find(key);
    int result = 0;
    bool same = (i >= 0) && (table[i].value == value);     /* unchanged? */
    if (!same) {
        if ((i < 0) && (n_keys >= MAX_PARAMS)) {
            result = -1;                   /* table full                     */
        } else {
            if (next_slot >= N_RECS) {
                compact();
            }
            append(active, next_slot, key, value);
            next_slot++;
            table_put(key, value);
        }
    }
    return result;
}

uint32_t ps_active_sector(void) { return active; }
uint32_t ps_records_used(void) { return next_slot; }
