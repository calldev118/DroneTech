/* pathfinder.c: the Mars Pathfinder priority inversion, replayed on FreeRTOS
 * (Lab 16.1, part B). Task names are Pathfinder's (Section 16.3); times are
 * scaled down to a 20 ms cycle (Pathfinder: 125 ms, 8 Hz).
 *
 *   bc_sched  pri 7  starts each cycle; resets the computer if bc_dist did
 *                    not finish in the last cycle (Pathfinder did the same)
 *   bc_dist   pri 6  2 ms into the cycle: takes the pipe lock, 0.5 ms of work
 *   comms     pri 4  3 ms into the cycle: 2 ms of work; in every 5th cycle a
 *                    long 25 ms burst (a big downlink)
 *   asi_met   pri 2  start of cycle: takes the pipe lock for 4 ms of work
 *
 *   make EXTRA=-DPATHFINDER=1   the lock is a binary semaphore: no inheritance
 *   make EXTRA=-DPATHFINDER=2   the lock is a mutex: priority inheritance
 */
#include "rtos_common.h"
#include "semphr.h"

enum { P_IDLE, P_SCHED, P_DIST, P_COMMS, P_MET, P_TELEM, P_N };
static const task_def_t defs[P_N] = {
    [P_IDLE]  = { "IDLE",     0,   0,     0,   0 },
    [P_SCHED] = { "bc_sched", 7,  20,    20, 256 },
    [P_DIST]  = { "bc_dist",  6,  20,   500, 256 },
    [P_COMMS] = { "comms",    4,  20,  2000, 256 },
    [P_MET]   = { "asi_met",  2,  20,  4000, 256 },
    [P_TELEM] = { "telem",    1,  10,     0, 512 },
};
static const uint8_t offset_ms[P_N] = { 0, 0, 2, 3, 0, 0 };
#define CYCLE_MS     20u
#define LONG_EVERY    5u           /* comms runs long in cycles 5, 10, 15 ... */
#define LONG_US   25000u
#define RUN_MS      400u

static SemaphoreHandle_t pipe;     /* Pathfinder's "information bus" pipe   */
static StaticSemaphore_t pipe_s;
static volatile uint32_t cycle, dist_done;
typedef struct { uint32_t wait, finish; } dist_log_t;
static dist_log_t dist_log[32];    /* bc_dist per cycle, stopwatch counts   */

static TickType_t first_wake(int id) { return CYCLE_MS + offset_ms[id]; }

static void sched_task(void *arg)
{
    (void)arg;
    TickType_t last = 0;
    vTaskDelayUntil(&last, first_wake(P_SCHED));
    iwdg_start(100u);
    for (;;) {
        uint32_t rel = tick_release(last);
        job_begin(P_SCHED, rel);
        if (cycle > 0 && dist_done != cycle) {      /* bc_dist missed cycle  */
            vTaskSuspendAll();                      /* nothing else runs now */
            trace_stop();
            blackbox_note(BB_DEADLINE, "bc_dist", cycle, ms_now());
            puts_("bc_sched: bc_dist did not finish cycle "); put_int((int32_t)cycle, 1);
            puts_(" -> reset\r\n");
            report_trace(wait_spin);
            while (!uart_idle()) { }                /* let the UART finish   */
            system_reset();                         /* as on Mars, 1997      */
        }
        cycle++;
        if (cycle == 4u) trace_start();             /* record cycles 4 and 5 */
        if (cycle == 7u) trace_stop();
        work_us(defs[P_SCHED].work_us);
        iwdg_kick();
        blackbox.last_kick_ms = blackbox.alive_ms = ms_now();
        job_end(P_SCHED, rel);
        vTaskDelayUntil(&last, CYCLE_MS);
    }
}

static void dist_task(void *arg)                    /* high priority          */
{
    (void)arg;
    TickType_t last = 0;
    vTaskDelayUntil(&last, first_wake(P_DIST));
    for (;;) {
        uint32_t rel = tick_release(last), c = cycle;
        job_begin(P_DIST, rel);
        trace_mark(EV_WAIT, P_DIST, 0);
        xSemaphoreTake(pipe, portMAX_DELAY);
        uint32_t got = stopwatch();
        trace_mark(EV_LOCK, P_DIST, 0);
        work_us(defs[P_DIST].work_us);
        trace_mark(EV_UNLOCK, P_DIST, 0);
        xSemaphoreGive(pipe);
        dist_log[c & 31u] = (dist_log_t){ got - rel, stopwatch() - rel };
        dist_done = c;
        job_end(P_DIST, rel);
        vTaskDelayUntil(&last, CYCLE_MS);
    }
}

static void comms_task(void *arg)                   /* medium, no lock        */
{
    (void)arg;
    TickType_t last = 0;
    vTaskDelayUntil(&last, first_wake(P_COMMS));
    for (;;) {
        uint32_t rel = tick_release(last);
        job_begin(P_COMMS, rel);
        work_us(cycle % LONG_EVERY == 0u ? LONG_US : defs[P_COMMS].work_us);
        job_end(P_COMMS, rel);
        vTaskDelayUntil(&last, CYCLE_MS);
    }
}

static void met_task(void *arg)                     /* low priority, holds lock */
{
    (void)arg;
    TickType_t last = 0;
    vTaskDelayUntil(&last, first_wake(P_MET));
    for (;;) {
        uint32_t rel = tick_release(last);
        job_begin(P_MET, rel);
        trace_mark(EV_WAIT, P_MET, 0);
        xSemaphoreTake(pipe, portMAX_DELAY);
        trace_mark(EV_LOCK, P_MET, 0);
        work_us(defs[P_MET].work_us);               /* writes its data       */
        trace_mark(EV_UNLOCK, P_MET, 0);
        xSemaphoreGive(pipe);
        job_end(P_MET, rel);
        vTaskDelayUntil(&last, CYCLE_MS);
    }
}

static void telem_task(void *arg)
{
    (void)arg;
    TickType_t last = 0;
    uint32_t shown = 0;
    for (;;) {
        vTaskDelayUntil(&last, 10u);
        uint32_t rel = tick_release(last);
        job_begin(P_TELEM, rel);
        while (shown < dist_done) {                 /* one line per cycle    */
            shown++;
            dist_log_t d = dist_log[shown & 31u];
            puts_("cycle "); put_int((int32_t)shown, 2);
            puts_(": bc_dist waited "); put_us(d.wait, 7);
            puts_(" us for the pipe, finished "); put_us(d.finish, 7);
            puts_(" us after release\r\n");
        }
        if (last == RUN_MS) {
            stats_freeze();
            report_tasks(wait_task);
            report_trace(wait_task);
            puts_("REPORT DONE\r\n");
        }
        job_end(P_TELEM, rel);
    }
}

void pathfinder_start(void)
{
    static const TaskFunction_t fn[P_N] = {
        0, sched_task, dist_task, comms_task, met_task, telem_task };
#if PATHFINDER == 1
    pipe = xSemaphoreCreateBinaryStatic(&pipe_s);
    xSemaphoreGive(pipe);
    puts_("Pathfinder replay: pipe lock = binary semaphore (no inheritance)\r\n");
#else
    pipe = xSemaphoreCreateMutexStatic(&pipe_s);
    puts_("Pathfinder replay: pipe lock = mutex (priority inheritance)\r\n");
#endif
    tasks_create(defs, P_N, fn);
}
