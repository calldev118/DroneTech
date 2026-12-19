/* test_crsf.c: host tests for crsf.c (Lab 17.2). Build and run: make test
 *
 *  1. known frames      the 300 frames of test_vectors.h decode exactly
 *  2. noise between     random bytes between the frames: every frame found
 *  3. bit errors        100,000 corrupted frames of each kind: how many get
 *                       through the CRC and the range check unnoticed?
 *  4. pure noise        10 million random bytes: what does a floating pin
 *                       or a wrong baud rate turn into?
 */
#include <stdio.h>
#include <string.h>
#include "crsf.h"
#include "test_vectors.h"

static uint64_t rng_state = 17u;

static uint32_t rnd(void)                         /* splitmix64, top 32 bits: a  */
{                                                 /* small generator whose       */
    uint64_t z = (rng_state += 0x9E3779B97F4A7C15ull);   /* successive values are */
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;          /* independent enough    */
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;          /* for bit-pair tests    */
    return (uint32_t)((z ^ (z >> 31)) >> 32);
}

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL: " __VA_ARGS__); } } while (0)

static uint32_t make_rc(uint8_t *f, const uint16_t ch[16])     /* encoder for test 3 */
{
    uint32_t acc = 0u, bits = 0u, n = 3u;
    f[0] = CRSF_SYNC; f[1] = 24u; f[2] = CRSF_TYPE_RC;
    for (int k = 0; k < 16; k++) {
        acc |= (uint32_t)ch[k] << bits;
        bits += 11u;
        while (bits >= 8u) { f[n++] = (uint8_t)acc; acc >>= 8; bits -= 8u; }
    }
    f[25] = crsf_crc8(&f[2], 23u);
    return 26u;
}

static void test_known(void)
{
    crsf_parser_t p; crsf_rc_t rc; crsf_link_t lk;
    crsf_init(&p);
    int nr = 0, nl = 0;
    for (uint32_t i = 0; i < sizeof stream; i++) {
        crsf_event_t e = crsf_feed(&p, stream[i], &rc, &lk);
        if (e == CRSF_RC) {
            CHECK(nr < N_RC && memcmp(rc.ch, exp_ch[nr], sizeof rc.ch) == 0, "rc %d\n", nr);
            nr++;
        } else if (e == CRSF_LINK) {
            CHECK(lk.rssi1 == exp_link[nl][0] && lk.rssi2 == exp_link[nl][1] &&
                  lk.lq == exp_link[nl][2] && lk.snr == exp_link[nl][3] &&
                  lk.power == exp_link[nl][4], "link %d\n", nl);
            nl++;
        }
    }
    CHECK(nr == N_RC && nl == N_LINK, "counts %d %d\n", nr, nl);
    printf("1. known frames: %d channel + %d link frames decoded, %u skipped bytes\n",
           nr, nl, p.skipped);
}

static void test_noise_between(void)
{
    crsf_parser_t p; crsf_rc_t rc; crsf_link_t lk;
    crsf_init(&p);
    int nr = 0;
    uint32_t added = 0, next_start = 0;
    for (uint32_t i = 0; i < sizeof stream; i++) {
        int at_start = (i == next_start);
        if (at_start) next_start += stream[i + 1] + 2u;
        if (at_start && (rnd() & 1u)) {                     /* noise before half the frames */
            uint32_t k = 1u + rnd() % 40u;
            for (uint32_t j = 0; j < k; j++) { crsf_feed(&p, (uint8_t)rnd(), &rc, &lk); added++; }
        }
        if (crsf_feed(&p, stream[i], &rc, &lk) == CRSF_RC) {
            CHECK(memcmp(rc.ch, exp_ch[nr], sizeof rc.ch) == 0, "noisy rc %d\n", nr);
            nr++;
        }
    }
    CHECK(nr == N_RC, "noisy count %d\n", nr);
    printf("2. %u noise bytes between frames: %d of %d channel frames found, %u CRC and "
           "%u length rejections\n", added, nr, N_RC, p.crc_err, p.len_err);
}

static void test_bit_errors(void)
{
    static const char *name[] = { "1 bit", "2 bits", "3 bits", "wire burst <= 8",
                                  "1 byte replaced", "2 bytes replaced", "4 bytes replaced" };
    printf("3. corrupted frames, 100,000 of each kind (frame A corrupted, then good B, C, D):\n");
    printf("   %-18s %10s %10s %10s %10s %8s %6s\n", "error", "rejected", "by CRC*",
           "by range", "UNNOTICED", "B late", "B lost");
    for (int kind = 0; kind < 7; kind++) {
        uint32_t unnoticed = 0, by_range = 0, by_crc = 0, b_lost = 0, b_late = 0;
        crsf_parser_t p; crsf_rc_t rc; crsf_link_t lk;
        crsf_init(&p);
        for (int t = 0; t < 100000; t++) {
            uint16_t a[16], b[16];
            uint8_t fa[26], fb[26];
            for (int k = 0; k < 16; k++) { a[k] = (uint16_t)(172u + rnd() % 1640u);
                                           b[k] = (uint16_t)(172u + rnd() % 1640u); }
            make_rc(fa, a); make_rc(fb, b);
            if (kind <= 2) {                                 /* distinct random bits */
                uint32_t used[3] = { 999, 999, 999 };
                for (int e = 0; e <= kind; e++) {
                    uint32_t bit;
                    do { bit = rnd() % 208u; } while (bit == used[0] || bit == used[1]);
                    used[e] = bit;
                    fa[bit / 8u] ^= (uint8_t)(1u << (bit % 8u));
                }
            } else if (kind == 3) {     /* burst of data bits in the order the UART sends
                                           them: bit 0 first in each byte                 */
                uint32_t len = 2u + rnd() % 7u, start = rnd() % (208u - len);
                uint32_t pat = 1u | (1u << (len - 1u)) | (rnd() & ((1u << len) - 1u));
                for (uint32_t j = 0; j < len; j++)
                    if (pat & (1u << j)) fa[(start + j) / 8u] ^= (uint8_t)(1u << ((start + j) % 8u));
            } else {                                         /* whole bytes replaced */
                int nb = kind == 4 ? 1 : kind == 5 ? 2 : 4;
                for (int e = 0; e < nb; e++) {
                    uint32_t i = rnd() % 26u;
                    uint8_t v;
                    do { v = (uint8_t)rnd(); } while (v == fa[i]);
                    fa[i] = v;
                }
            }
            int got_b = 0, bad = 0;
            uint16_t c[16], d[16];
            uint8_t fc[26], fd[26];
            for (int k = 0; k < 16; k++) { c[k] = (uint16_t)(172u + rnd() % 1640u);
                                           d[k] = (uint16_t)(172u + rnd() % 1640u); }
            make_rc(fc, c); make_rc(fd, d);
            for (int i = 0; i < 26; i++) {
                if (crsf_feed(&p, fa[i], &rc, &lk) == CRSF_RC) {
                    if (memcmp(rc.ch, a, sizeof a) != 0) bad = 1;
                }
            }
            for (int i = 0; i < 78; i++) {                   /* then B, C and D */
                uint8_t byte = i < 26 ? fb[i] : i < 52 ? fc[i - 26] : fd[i - 52];
                if (crsf_feed(&p, byte, &rc, &lk) == CRSF_RC) {
                    if (memcmp(rc.ch, b, sizeof b) == 0) { got_b = 1; b_late += i > 25; }
                    else if (memcmp(rc.ch, c, sizeof c) != 0 &&
                             memcmp(rc.ch, d, sizeof d) != 0) bad = 1;
                }
            }
            if (bad) unnoticed++;
            else if (p.range_err) by_range++;
            else by_crc++;
            if (!got_b) b_lost++;
            crsf_init(&p);                                   /* fresh start each trial */
        }
        printf("   %-18s %10u %10u %10u %10u %8u %6u\n", name[kind], by_crc + by_range,
               by_crc, by_range, unnoticed, b_late, b_lost);
        if (kind == 0 || kind == 2 || kind == 4) CHECK(unnoticed == 0, "%s got through\n",
                                                       name[kind]);
        CHECK(b_lost < 50u, "too many good frames lost after %s\n", name[kind]);
    }
    printf("   * or by the sync and length checks, when the error hit those bytes. B late: the\n"
           "     good frame after the bad one came out only after more bytes had arrived;\n"
           "     B lost: a false frame that passed the CRC by chance swallowed its start\n");
}

static void test_pure_noise(void)
{
    crsf_parser_t p; crsf_rc_t rc; crsf_link_t lk;
    crsf_init(&p);
    uint32_t ev[4] = { 0, 0, 0, 0 };
    for (uint32_t i = 0; i < 10000000u; i++) ev[crsf_feed(&p, (uint8_t)rnd(), &rc, &lk)]++;
    printf("4. 10,000,000 random bytes: %u channel frames, %u link frames, %u other "
           "frames accepted; %u CRC, %u length, %u range rejections\n",
           ev[CRSF_RC], ev[CRSF_LINK], ev[CRSF_OTHER], p.crc_err, p.len_err, p.range_err);
    CHECK(ev[CRSF_RC] == 0, "noise became a channel frame\n");
}

int main(void)
{
    test_known();
    test_noise_between();
    test_bit_errors();
    test_pure_noise();
    printf(fails ? "%d CHECKS FAILED\n" : "all checks passed\n", fails);
    return fails != 0;
}
