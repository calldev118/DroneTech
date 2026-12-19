/* chute_rule.c: the decisions of ArduCopter's Copter::parachute_check()
 * (ArduCopter/crash_check.cpp, 4.7.3) as one plain C function, for Lab 41.5's
 * MC/DC test. One call is one main-loop pass. The parachute library's own checks
 * are left out; the barometer and the counter are passed in, so a test is one line:
 *   enabled armed released mode_ok landed count alt_cm alt_min_m angle baro baro0 limit
 * Output per line: 0 return, 1 count up, 2 reset, 3 release (and the new count). */
#include <stdio.h>

struct in {
    int enabled, armed, released, mode_ok, landed, count;
    long alt_cm, alt_min_m;
    float angle, baro, baro_start;
    int limit;
};

static int chute_rule(struct in *x)
{
    if (!x->enabled) {
        return 0;
    }
    if (!x->armed) {
        x->count = 0;
        return 0;
    }
    if (x->released) {
        return 0;
    }
    if (!x->mode_ok || x->landed) {
        x->count = 0;
        return 0;
    }
    /* the first loss of control must be seen above CHUTE_ALT_MIN */
    if (x->count == 0 && x->alt_min_m != 0 && x->alt_cm < x->alt_min_m * 100) {
        return 0;
    }
    if (x->angle <= 30.0f) {
        if (x->count > 0) {
            x->count--;
        }
        return 0;
    }
    if (x->count < x->limit) {
        x->count++;
    }
    if (x->count == 1) {
        x->baro_start = x->baro;
        return 1;
    } else if (x->baro >= x->baro_start) {
        x->count = 0;
        return 2;
    } else if (x->count >= x->limit) {
        x->count = 0;
        return 3;
    }
    return 1;
}

int main(void)
{
    struct in x;
    while (scanf("%d %d %d %d %d %d %ld %ld %f %f %f %d", &x.enabled, &x.armed,
                 &x.released, &x.mode_ok, &x.landed, &x.count, &x.alt_cm,
                 &x.alt_min_m, &x.angle, &x.baro, &x.baro_start, &x.limit) == 12) {
        int r = chute_rule(&x);
        printf("%d %d\n", r, x.count);
    }
    return 0;
}
