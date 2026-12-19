/* test_param_store.c: unit tests and a power-cut torture test (Lab 16.2).
 *   make test      build with sanitizers and run
 * Every test prints one line; the program returns 1 if any check failed. */
#include <stdio.h>
#include <string.h>
#include "param_store.h"
#include "flash_sim.h"

int naive_init(void);
int naive_get(uint16_t key, float *v);
int naive_set(uint16_t key, float value);

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("  FAIL line %d: %s\n", __LINE__, #c); } } while (0)
#define N_KEYS 20u

static void wipe(void) { memset(flash_mem, 0xFF, sizeof flash_mem); flash_reset_counts(); }

static void test_basic(void)
{
    float v = 0;
    wipe();
    CHECK(ps_init() == 1);                          /* blank flash: formatted */
    CHECK(ps_get(7, &v) == 0);
    CHECK(ps_set(7, 1.5f) == 0);
    CHECK(ps_get(7, &v) == 1 && v == 1.5f);
    CHECK(ps_init() == 0);                          /* "reboot"               */
    CHECK(ps_get(7, &v) == 1 && v == 1.5f);
    uint32_t used = ps_records_used();
    CHECK(ps_set(7, 1.5f) == 0 && ps_records_used() == used);  /* no change, no write */
    printf("basic: set, get, survive a reboot, skip unchanged values\n");
}

static void test_compaction(void)
{
    float v;
    wipe();
    ps_init();
    for (uint32_t i = 0; i < 5000u; i++) ps_set((uint16_t)(i % N_KEYS), (float)i);
    CHECK(ps_init() == 0);
    int ok = 1;
    for (uint32_t k = 0; k < N_KEYS; k++)
        ok &= ps_get((uint16_t)k, &v) == 1 && v == (float)(5000u - N_KEYS + k);
    CHECK(ok);
    printf("compaction: 5,000 saves of %u keys, %u + %u sector erases, all values right\n",
           N_KEYS, flash_erases[0], flash_erases[1]);
}

/* A save sequence: key k gets value 1000*round + k. Cut the power after
 * `cut` flash operations, reboot, and check every key. */
static int torture_one(uint32_t cut, uint32_t *lost, uint32_t *torn)
{
    static float committed[N_KEYS];
    volatile uint32_t r = 0, k = 0;
    wipe();
    ps_init();
    for (uint32_t i = 0; i < N_KEYS; i++) { ps_set((uint16_t)i, (float)i); committed[i] = (float)i; }
    flash_arm_cut(cut, cut * 2654435761u);
    if (setjmp(power_cut) == 0) {
        for (r = 1; r < 60u; r++)
            for (k = 0; k < N_KEYS; k++) {
                ps_set((uint16_t)k, (float)(1000u * r + k));
                committed[k] = (float)(1000u * r + k);
            }
        flash_arm_cut(0, 0);
        return 0;                                   /* finished before the cut */
    }
    flash_arm_cut(0, 0);
    ps_init();                                      /* reboot after the cut   */
    for (uint32_t i = 0; i < N_KEYS; i++) {
        float v;
        int have = ps_get((uint16_t)i, &v);
        float being_written = (float)(1000u * r + i);
        if (!have) (*lost)++;
        else if (v != committed[i] && !(i == k && v == being_written)) (*torn)++;
    }
    CHECK(ps_set(3, 42.0f) == 0);                   /* still usable           */
    return 1;
}

static void test_torture(void)
{
    uint32_t cuts = 0, lost = 0, torn = 0;
    for (uint32_t cut = 1; cut < 3000u; cut++) cuts += (uint32_t)torture_one(cut, &lost, &torn);
    CHECK(cuts > 1000u && lost == 0 && torn == 0);
    printf("power cuts: %u cut points, %u parameters lost, %u wrong\n", cuts, lost, torn);
}

/* The naive store under the same kind of cuts: returns -1 if the save
 * sequence finished first, else how many parameters were lost. */
static int naive_one(uint32_t cut)
{
    volatile uint32_t r = 0, k = 0;
    wipe();
    for (uint32_t i = 0; i < N_KEYS; i++) naive_set((uint16_t)i, (float)i);
    flash_arm_cut(cut, cut * 2654435761u);
    if (setjmp(power_cut) == 0) {
        for (r = 1; r < 5u; r++)
            for (k = 0; k < N_KEYS; k++) naive_set((uint16_t)k, (float)(1000u * r + k));
        flash_arm_cut(0, 0);
        return -1;
    }
    flash_arm_cut(0, 0);
    naive_init();
    int miss = 0;
    for (uint32_t i = 0; i < N_KEYS; i++) { float v; if (!naive_get((uint16_t)i, &v)) miss++; }
    return miss;
}

static void test_naive(void)
{
    uint32_t cuts = 0, bad_cuts = 0, lost = 0;
    for (uint32_t cut = 1; cut < 2000u; cut++) {
        int miss = naive_one(cut);
        if (miss < 0) continue;
        cuts++;
        lost += (uint32_t)miss;
        if (miss) bad_cuts++;
    }
    printf("naive (erase, rewrite all): %u cut points, %u lost parameters at %u of them "
           "(%.0f %%)\n", cuts, lost, bad_cuts, 100.0 * bad_cuts / cuts);
    CHECK(bad_cuts > 0);                            /* the naive way does fail */
}

int main(void)
{
    test_basic();
    test_compaction();
    test_torture();
    test_naive();
    printf(fails ? "%d CHECKS FAILED\n" : "all checks passed\n", fails);
    return fails ? 1 : 0;
}
