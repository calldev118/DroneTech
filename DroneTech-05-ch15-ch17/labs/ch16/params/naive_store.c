/* naive_store.c: the obvious way, for comparison (Lab 16.2): keep all the
 * parameters in one sector; to save, erase it and write them all again.
 * A power cut during the erase or the rewrite loses parameters. */
#include "param_store.h"
#include "flash_sim.h"

static struct { uint16_t key; float value; } t[MAX_PARAMS];
static uint32_t n;

int naive_init(void)
{
    n = 0;
    for (uint32_t i = 0; i < MAX_PARAMS; i++) {
        const uint8_t *p = &flash_mem[i * 8u];
        uint16_t key = (uint16_t)(p[0] | p[1] << 8), crc = (uint16_t)(p[2] | p[3] << 8);
        if (key == 0xFFFFu) break;
        float v; uint8_t *vb = (uint8_t *)&v;
        for (int k = 0; k < 4; k++) vb[k] = p[4 + k];
        uint8_t b[6] = { p[0], p[1], p[4], p[5], p[6], p[7] };
        if (crc != crc16_ccitt(b, 6)) continue;          /* damaged entry */
        t[n].key = key; t[n].value = v; n++;
    }
    return 0;
}

int naive_get(uint16_t key, float *v)
{
    for (uint32_t i = 0; i < n; i++) if (t[i].key == key) { *v = t[i].value; return 1; }
    return 0;
}

int naive_set(uint16_t key, float value)
{
    uint32_t i = 0;
    while (i < n && t[i].key != key) i++;
    if (i == n) { if (n == MAX_PARAMS) return -1; t[n++].key = key; }
    t[i].value = value;
    flash_erase(0);                                      /* all gone ...   */
    for (uint32_t k = 0; k < n; k++) {                   /* ... write back */
        uint8_t rec[8];
        const uint8_t *vb = (const uint8_t *)&t[k].value;
        rec[0] = (uint8_t)t[k].key; rec[1] = (uint8_t)(t[k].key >> 8);
        for (int j = 0; j < 4; j++) rec[4 + j] = vb[j];
        uint8_t b[6] = { rec[0], rec[1], rec[4], rec[5], rec[6], rec[7] };
        uint16_t crc = crc16_ccitt(b, 6);
        rec[2] = (uint8_t)crc; rec[3] = (uint8_t)(crc >> 8);
        flash_program(k * 8u, rec, 8);
    }
    return 0;
}
