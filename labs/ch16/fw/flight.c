/* flight.c: RD-1's flight-loop skeleton on FreeRTOS (Lab 16.1, part A).
 *
 * Seven tasks at the rates a flight controller uses. The real computations
 * (filters, estimator, controllers: Chapters 18 to 20) are not written yet, so
 * each job "works" for its time budget with work_us(). Everything else is
 * real: the kernel and its context switches, the timer interrupt that starts
 * each 1 kHz loop, the queues between tasks, the mutex on the shared SPI bus,
 * the stopwatch, the health monitor and the independent watchdog.
 *
 *   make                 run 2 s, then print the timing report and a trace
 *   make EXTRA=-DFAULT=1 at 1 s the barometer stops answering and the nav
 *                        task waits for it for ever: the watchdog resets
 *   make EXTRA=-DFAULT=2 at 1 s a division by zero: HardFault, then reset
 */
#include "rtos_common.h"
#include "queue.h"
#include "semphr.h"

enum { T_IDLE, T_RATE, T_ATT, T_RC, T_NAV, T_LOG, T_HEALTH, T_TELEM, N_TASKS };

static const task_def_t defs[N_TASKS] = {
    /*            name     pri  T ms  C us  stack (words) */
    [T_IDLE]   = { "IDLE",   0,    0,    0,   0 },
    [T_RATE]   = { "rate",   7,    1,  120, 256 },  /* gyro filter, rate PID, mixer */
    [T_ATT]    = { "att",    6,    4,  150, 256 },  /* attitude estimate, control   */
    [T_RC]     = { "rc",     5,   10,   80, 256 },  /* receiver -> setpoints        */
    [T_NAV]    = { "nav",    4,   20, 1500, 512 },  /* baro, GNSS, position         */
    [T_LOG]    = { "logger", 3,   50,  800, 384 },  /* log queue -> flash pages     */
    [T_HEALTH] = { "health", 2,   50,   20, 256 },  /* deadlines, watchdog          */
    [T_TELEM]  = { "telem",  1,  100, 3000, 512 },  /* telemetry, reports           */
};
static const uint16_t beat_limit_ms[N_TASKS] = { 0, 5, 12, 30, 60, 150, 150, 300 };

#ifndef RUN_MS
#define RUN_MS 2000u                 /* report after this long */
#endif
#define TRACE_AT_MS 1000u            /* trace from here until the buffer is full */
#define WATCHDOG_MS 100u

typedef struct { float rate_sp[3]; float thrust; } setpoint_t;
typedef struct { uint32_t t; int16_t gyro[3]; int16_t motor[4]; uint16_t pad; } logrec_t;

static QueueHandle_t rc_box, att_box, log_q;   /* two mailboxes, one queue */
static SemaphoreHandle_t spi2;                 /* baro and log flash share SPI2 */
static volatile uint32_t loop_stamp;           /* when TIM2 fired          */
static volatile uint32_t log_dropped, rate_missed;
#define N_SAMPLES 2000u                        /* rate-loop timing, one per loop */
static uint16_t rate_resp[N_SAMPLES], rate_start[N_SAMPLES];   /* 0.1 us     */
static volatile uint32_t n_samples;
static volatile int fault_now;

/* ------------------------------------------------ the 1 kHz loop timer */
void TIM2_IRQHandler(void)
{
    uint32_t now = stopwatch();
    TIM2->SR = ~TIM_SR_UIF;                         /* clear the flag first */
    loop_stamp = now;
    trace_mark_isr(EV_RELEASE, T_RATE, 0);
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(handle[T_RATE], &woken);
    portYIELD_FROM_ISR(woken);                      /* switch on the way out */
}

/* ------------------------------------------------ tasks */
static void rate_task(void *arg)
{
    (void)arg;
    setpoint_t sp = { 0 };
    for (;;) {
        uint32_t n = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
        if (n == 0) continue;                       /* timer stopped?       */
        if (n > 1) rate_missed += n - 1;            /* loops we were late for */
        uint32_t rel = loop_stamp;
        job_begin(T_RATE, rel);
        xQueuePeek(att_box, &sp, 0);                /* newest rate setpoint */
        work_us(defs[T_RATE].work_us);              /* Ch 18-20 code goes here */
        blackbox.alive_ms = ms_now();
        logrec_t rec = { .t = rel };
        if (xQueueSend(log_q, &rec, 0) != pdTRUE) log_dropped++;
        if (ms_now() - beat[T_HEALTH] > 75u)        /* health task starved?  */
            blackbox_note(BB_STARVED, defs[switched_from[T_RATE]].name,
                          ms_now() - beat[T_HEALTH], ms_now());
        job_end(T_RATE, rel);
        if (n_samples < N_SAMPLES && ms_now() >= 10u) {
            uint32_t k = n_samples++;
            rate_resp[k]  = (uint16_t)((stopwatch() - rel) * 10u / SW_PER_US);
            rate_start[k] = (uint16_t)((st[T_RATE].last_start - rel) * 10u / SW_PER_US);
        }
    }
}

static void att_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    setpoint_t sp = { 0 };
    for (;;) {
        if (xTaskDelayUntil(&last, defs[T_ATT].period_ms) == pdFALSE) st[T_ATT].late++;
        uint32_t rel = tick_release(last);
        job_begin(T_ATT, rel);
        xQueuePeek(rc_box, &sp, 0);                 /* pilot's command      */
        work_us(defs[T_ATT].work_us);
        xQueueOverwrite(att_box, &sp);              /* to the rate loop     */
        job_end(T_ATT, rel);
    }
}

static void rc_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    setpoint_t sp = { .thrust = 0.5f };
    for (;;) {
        xTaskDelayUntil(&last, defs[T_RC].period_ms);
        uint32_t rel = tick_release(last);
        job_begin(T_RC, rel);
        work_us(defs[T_RC].work_us);
        xQueueOverwrite(rc_box, &sp);               /* mailbox: newest wins */
        job_end(T_RC, rel);
    }
}

static int baro_ready(void) { return !fault_now; }  /* FAULT=1: never again */

static void nav_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        xTaskDelayUntil(&last, defs[T_NAV].period_ms);
        uint32_t rel = tick_release(last);
        job_begin(T_NAV, rel);
        xSemaphoreTake(spi2, portMAX_DELAY);        /* barometer on SPI2    */
        work_us(50);
        while (!baro_ready()) { }                   /* the bug: no time-out */
        xSemaphoreGive(spi2);
        work_us(defs[T_NAV].work_us - 50u);
        job_end(T_NAV, rel);
    }
}

static void logger_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    logrec_t rec;
    for (;;) {
        xTaskDelayUntil(&last, defs[T_LOG].period_ms);
        uint32_t rel = tick_release(last);
        job_begin(T_LOG, rel);
        uint32_t bytes = 0;
        while (xQueueReceive(log_q, &rec, 0) == pdTRUE) bytes += sizeof rec;
        for (uint32_t page = 0; page * 256u < bytes; page++) {
            xSemaphoreTake(spi2, portMAX_DELAY);    /* flash chip on SPI2   */
            work_us(defs[T_LOG].work_us / 4u);      /* 256 bytes at 10.5 MHz */
            xSemaphoreGive(spi2);                   /* free while it programs */
        }
        job_end(T_LOG, rel);
    }
}

static void health_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    iwdg_start(WATCHDOG_MS);
    for (;;) {
        xTaskDelayUntil(&last, defs[T_HEALTH].period_ms);
        uint32_t rel = tick_release(last);
        job_begin(T_HEALTH, rel);
        TickType_t now = xTaskGetTickCount();
        int ok = 1;
        for (int i = T_RATE; i < N_TASKS; i++)
            if (i != T_HEALTH && now - beat[i] > beat_limit_ms[i]) {
                blackbox_note(BB_STARVED, defs[i].name, now - beat[i], now);
                ok = 0;
            }
        if (ok) { iwdg_kick(); blackbox.last_kick_ms = now; }  /* feed the dog */
        work_us(defs[T_HEALTH].work_us);
        job_end(T_HEALTH, rel);
    }
}

static void telem_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    int reported = 0;
    for (;;) {
        xTaskDelayUntil(&last, defs[T_TELEM].period_ms);
        uint32_t rel = tick_release(last);
        job_begin(T_TELEM, rel);
        work_us(defs[T_TELEM].work_us);             /* MAVLink packing (Ch 17) */
        uint32_t now = (uint32_t)last;
#if defined(FAULT)
        if (now >= 1000u && blackbox.boots == 1u) {
#if FAULT == 1
            fault_now = 1;                          /* baro stops answering  */
#elif FAULT == 2
            SCB_CCR |= 1u << 4;                     /* trap integer divide by 0 */
            volatile uint32_t zero = 0;
            loop_stamp = 1000u / zero;
#endif
        }
#endif
        if (now % 500u == 0u) {
            puts_("t "); put_int((int32_t)now, 5); puts_(" ms, rate loops ");
            put_int((int32_t)st[T_RATE].n, 1); puts_(", missed ");
            put_int((int32_t)rate_missed, 1); puts_("\r\n");
        }
        job_end(T_TELEM, rel);
        if (!reported && now >= RUN_MS) {           /* printing is not timed */
            reported = 1;
            trace_stop();
            uint32_t ns = n_samples, missed = rate_missed, dropped = log_dropped;
            n_samples = N_SAMPLES;                  /* stop sampling          */
            stats_t r = st[T_RATE];
            stats_freeze();
            report_tasks(wait_task);
            puts_("rate period min "); put_us(r.p_min, 1);
            puts_(" max "); put_us(r.p_max, 1);
            puts_(" us, loops missed "); put_int((int32_t)missed, 1);
            puts_(", log records dropped "); put_int((int32_t)dropped, 1);
            puts_("\r\n");
            report_trace(wait_task);
            puts_("rate samples "); put_int((int32_t)ns, 1);
            puts_(": response and start latency, 0.1 us\r\n");
            for (uint32_t k = 0; k < ns; k++) {
                if (uart_free() < 64u) wait_task();
                puts_("S "); put_int(rate_resp[k], 1); putc_(' ');
                put_int(rate_start[k], 1); puts_("\r\n");
            }
            puts_("REPORT DONE\r\n");
        }
        beat[T_TELEM] = xTaskGetTickCount();
    }
}

/* ------------------------------------------------ start-up */
static StaticQueue_t rc_qs, att_qs, log_qs;
static uint8_t rc_store[sizeof(setpoint_t)], att_store[sizeof(setpoint_t)];
static uint8_t log_store[80 * sizeof(logrec_t)];
static StaticSemaphore_t spi2_s;

void flight_start(void)
{
    static const TaskFunction_t fn[N_TASKS] = {
        0, rate_task, att_task, rc_task, nav_task, logger_task, health_task, telem_task };
    rc_box  = xQueueCreateStatic(1, sizeof(setpoint_t), rc_store, &rc_qs);
    att_box = xQueueCreateStatic(1, sizeof(setpoint_t), att_store, &att_qs);
    log_q   = xQueueCreateStatic(80, sizeof(logrec_t), log_store, &log_qs);
    spi2    = xSemaphoreCreateMutexStatic(&spi2_s);
    tasks_create(defs, N_TASKS, fn);
    puts_("flight skeleton: 7 tasks, rate loop on TIM2 at 1 kHz, watchdog 100 ms\r\n");
    trace_at = TRACE_AT_MS;
    loop_timer_start(1000u, 0x60);    /* 0x60: less urgent than 0x50, may call the kernel */
}
