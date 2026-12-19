/* flash_sim.c: NOR flash with power cuts, for host tests (Lab 16.2). */
#include "flash_sim.h"

uint8_t flash_mem[N_SECTORS * SECTOR_SIZE];
uint32_t flash_ops, flash_erases[N_SECTORS];
jmp_buf power_cut;
static uint32_t cut_at, rng;

static uint32_t next_rand(void)            /* xorshift: repeatable "noise"   */
{
    rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
    return rng;
}

void flash_reset_counts(void)
{
    flash_ops = 0;
    for (uint32_t s = 0; s < N_SECTORS; s++) flash_erases[s] = 0;
}

void flash_arm_cut(uint32_t after_ops, uint32_t seed)
{
    cut_at = after_ops ? flash_ops + after_ops : 0u;
    rng = seed | 1u;
}

static int cut_now(void)
{
    flash_ops++;
    return cut_at != 0u && flash_ops == cut_at;
}

void flash_erase(uint32_t sector)
{
    uint8_t *p = &flash_mem[sector * SECTOR_SIZE];
    if (cut_now()) {                       /* half-erased: some bytes 0xFF   */
        for (uint32_t i = 0; i < SECTOR_SIZE; i++)
            if (next_rand() & 1u) p[i] = 0xFFu;
        longjmp(power_cut, 1);
    }
    for (uint32_t i = 0; i < SECTOR_SIZE; i++) p[i] = 0xFFu;
    flash_erases[sector]++;
}

void flash_program(uint32_t addr, const void *data, uint32_t len)
{
    const uint8_t *d = data;
    uint32_t n = len;
    int cut = cut_now();
    if (cut) n = next_rand() % len;       /* only the first n bytes land    */
    for (uint32_t i = 0; i < n; i++) flash_mem[addr + i] &= d[i];
    if (cut) {
        if (n < len) flash_mem[addr + n] &= (uint8_t)(d[n] | next_rand());
        longjmp(power_cut, 1);
    }
}
