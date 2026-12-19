/* Lab 30.1: how late does Linux wake a periodic loop?
 *
 * A flight controller's rate loop must run every 2.5 ms (400 Hz) or 1 ms (1 kHz), on
 * time, every time. This program asks Linux for exactly that: it sleeps until an
 * absolute deadline (clock_nanosleep with TIMER_ABSTIME), notes how late it woke up,
 * and sets the next deadline one period later. It records every lateness in
 * nanoseconds to a binary file of int64 values.
 *
 *   gcc -O2 -o jitter jitter.c
 *   ./jitter <rate_hz> <seconds> <out.bin> [slack_ns] [fifo]
 *
 * slack_ns  sets the timer slack (prctl PR_SET_TIMERSLACK); Linux's default for an
 *           ordinary task is 50,000 ns: it may wake us up to 50 us late on purpose,
 *           to group wake-ups and save power.
 * fifo      asks for the real-time scheduler (SCHED_FIFO, priority 80); an ordinary
 *           user is normally refused (EPERM), and the program says so and goes on.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <time.h>

static int64_t ns(const struct timespec *t) { return (int64_t)t->tv_sec * 1000000000LL + t->tv_nsec; }

int main(int argc, char **argv)
{
    if (argc < 4) { fprintf(stderr, "usage: %s rate_hz seconds out.bin [slack_ns] [fifo]\n", argv[0]); return 2; }
    double rate = atof(argv[1]), secs = atof(argv[2]);
    long n = (long)(rate * secs), period = (long)(1e9 / rate);
    if (argc > 4 && prctl(PR_SET_TIMERSLACK, atol(argv[4]), 0, 0, 0) != 0)
        fprintf(stderr, "timerslack: %s\n", strerror(errno));
    if (argc > 5) {
        struct sched_param sp = { .sched_priority = 80 };
        if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0)
            printf("SCHED_FIFO refused: %s\n", strerror(errno));
        else
            printf("SCHED_FIFO granted\n");
    }
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0)          /* no page faults mid-loop */
        printf("mlockall refused: %s\n", strerror(errno));
    printf("timer slack now %d ns\n", prctl(PR_GET_TIMERSLACK, 0, 0, 0, 0));

    int64_t *late = calloc(n, sizeof *late);
    struct timespec next, now;
    clock_gettime(CLOCK_MONOTONIC, &next);
    for (long i = 0; i < n; i++) {
        next.tv_nsec += period;                            /* next absolute deadline */
        while (next.tv_nsec >= 1000000000L) {              /* carry into seconds */
            next.tv_nsec -= 1000000000L;
            next.tv_sec++;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        clock_gettime(CLOCK_MONOTONIC, &now);
        late[i] = ns(&now) - ns(&next);                    /* how late we woke */
    }
    FILE *f = fopen(argv[3], "wb");
    fwrite(late, sizeof *late, n, f);
    fclose(f);
    printf("%ld samples written to %s\n", n, argv[3]);
    return 0;
}
