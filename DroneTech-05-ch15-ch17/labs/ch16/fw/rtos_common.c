/* rtos_common.c: task creation, timing statistics, trace and reports. */
#include "rtos_common.h"

const task_def_t *task_defs;
int n_tasks;
TaskHandle_t handle[MAX_TASKS];
stats_t st[MAX_TASKS];
volatile TickType_t beat[MAX_TASKS];
volatile uint8_t switched_from[MAX_TASKS];

/* ---------------------------------------------------------------- tasks
 * Static allocation: every stack and task control block is an array fixed at
 * link time, so the map file shows all the RAM the tasks will ever use. */
#define STACK_POOL_WORDS 3584u
static StackType_t stack_pool[STACK_POOL_WORDS];
static StaticTask_t tcb[MAX_TASKS];

void tasks_create(const task_def_t *defs, int n, const TaskFunction_t fn[])
{
    uint32_t used = 0;
    task_defs = defs; n_tasks = n;
    for (int i = 1; i < n; i++) {                    /* 0 is the idle task     */
        configASSERT(used + defs[i].stack_words <= STACK_POOL_WORDS);
        handle[i] = xTaskCreateStatic(fn[i], defs[i].name, defs[i].stack_words,
                                      (void *)i, defs[i].prio,
                                      &stack_pool[used], &tcb[i]);
        vTaskSetTaskNumber(handle[i], (UBaseType_t)i);  /* the trace's task id */
        used += defs[i].stack_words;
        st[i].r_min = st[i].p_min = UINT32_MAX;
    }
}

/* ---------------------------------------------------------------- timing */
static volatile uint32_t tick_stamp[64];         /* stopwatch at each tick */

volatile TickType_t trace_at = portMAX_DELAY;

void vApplicationTickHook(void)                  /* in the SysTick interrupt */
{
    TickType_t now = xTaskGetTickCountFromISR();
    tick_stamp[now & 63u] = stopwatch();
    if (now == trace_at) trace_start();
}

uint32_t tick_release(TickType_t tick) { return tick_stamp[tick & 63u]; }

#define WARMUP_MS 10u              /* while the tasks start: not counted */

void job_begin(int id, uint32_t release)
{
    stats_t *s = &st[id];
    uint32_t now = stopwatch();
    if (xTaskGetTickCount() < WARMUP_MS) { s->last_start = now; return; }
    if (now - release > s->s_max) s->s_max = now - release;
    if (s->n) {                              /* from the second counted job */
        uint32_t p = now - s->last_start;
        if (p < s->p_min) s->p_min = p;
        if (p > s->p_max) s->p_max = p;
    }
    s->last_start = now;
}

void job_end(int id, uint32_t release)
{
    stats_t *s = &st[id];
    uint32_t r = stopwatch() - release;
    beat[id] = xTaskGetTickCount();
    if (beat[id] < WARMUP_MS) return;
    if (r < s->r_min) s->r_min = r;
    if (r > s->r_max) s->r_max = r;
    s->r_sum += r;
    if (task_defs[id].period_ms && r > task_defs[id].period_ms * 1000u * SW_PER_US)
        s->late++;                                    /* deadline = period */
    s->n++;
    trace_mark(EV_END, (uint8_t)id, 0);
}

/* ---------------------------------------------------------------- hooks */
void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    blackbox_note(BB_STACK, name, 0, ms_now());
    taskDISABLE_INTERRUPTS();
    for (;;) { }                                     /* watchdog resets */
}

/* Called by HardFault_Handler with the stacked frame: R0-R3, R12, LR, PC, xPSR.
 * Note where and why, then reset at once: waiting for the watchdog would
 * leave the motors without new commands for up to 100 ms. */
void fault_record(uint32_t *frame)
{
    blackbox.pc = frame[6];
    blackbox.lr = frame[5];
    blackbox.cfsr = SCB_CFSR;
    blackbox_note(BB_HARDFAULT, pcTaskGetName(NULL), SCB_HFSR, ms_now());
    system_reset();
}

void assert_failed(const char *file, int line)
{
    (void)file;
    blackbox_note(BB_ASSERT, "assert", (uint32_t)line, 0);
    taskDISABLE_INTERRUPTS();
    for (;;) { }
}

/* ---------------------------------------------------------------- trace */
typedef struct { uint32_t t; uint8_t kind, task; uint16_t arg; } event_t;
#define TRACE_N 1536u
static event_t trace[TRACE_N];
static volatile uint32_t trace_n, trace_t0;
static volatile uint8_t tracing, running;

void trace_start(void) { trace_n = 0; trace_t0 = stopwatch(); tracing = 1; }
void trace_stop(void)  { tracing = 0; }
int  trace_active(void) { return tracing; }

static void add(uint32_t t, uint8_t kind, uint8_t task, uint16_t arg)
{
    if (tracing && trace_n < TRACE_N) {
        trace[trace_n] = (event_t){ t - trace_t0, kind, task, arg };
        trace_n++;
    }
}

/* Called by the kernel at every context switch, interrupts masked */
void trace_switch(uint32_t task)
{
    switched_from[task] = running;
    running = (uint8_t)task;
    add(stopwatch(), EV_RUN, (uint8_t)task, 0);
}

void trace_inherit(uint32_t task, uint32_t prio) { add(stopwatch(), EV_PRIO, (uint8_t)task, (uint16_t)prio); }

void trace_mark_at(uint32_t t, uint8_t kind, uint8_t task, uint16_t arg)
{
    taskENTER_CRITICAL();                /* the TIM2 interrupt also writes */
    add(t, kind, task, arg);
    taskEXIT_CRITICAL();
}

void trace_mark(uint8_t kind, uint8_t task, uint16_t arg)
{
    trace_mark_at(stopwatch(), kind, task, arg);
}

void trace_mark_isr(uint8_t kind, uint8_t task, uint16_t arg)
{
    UBaseType_t m = taskENTER_CRITICAL_FROM_ISR();
    add(stopwatch(), kind, task, arg);
    taskEXIT_CRITICAL_FROM_ISR(m);
}

/* ---------------------------------------------------------------- reports */
void wait_task(void) { vTaskDelay(1); }
void wait_spin(void) { }                         /* the UART interrupt still runs */

static void room(wait_fn wait)
{
    while (uart_free() < 160u) wait();
}

void boot_report(int clock_ok)
{
    uint32_t f = reset_flags();
    if (blackbox.magic != BB_MAGIC) {            /* power-on: RAM holds noise */
        blackbox = (blackbox_t){ .magic = BB_MAGIC };
    }
    blackbox.boots++;
    puts_("\r\nRD-1 RTOS bench, " BOARD_NAME ", FreeRTOS " tskKERNEL_VERSION_NUMBER);
    puts_(clock_ok == 0 ? ", PLL ok\r\n" : ", PLL FAILED\r\n");
    puts_("boot "); put_int((int32_t)blackbox.boots, 1);
    puts_(", reset flags "); put_hex(f, 8);
    if (f & RCC_CSR_IWDGRSTF) puts_(": independent watchdog");
    else if (f & RCC_CSR_SFTRSTF) puts_(": software reset");
    else if (f & RCC_CSR_PORRSTF) puts_(": power-on");
    else if (f & RCC_CSR_PINRSTF) puts_(": reset pin");
    puts_("\r\n");
    if (blackbox.cause != BB_NONE) {
        static const char *const why[] = { "", "task starved", "deadline missed",
                                           "HardFault", "stack overflow", "assert" };
        puts_("black box: "); puts_(why[blackbox.cause]);
        puts_(", task \""); for (int i = 0; i < 8 && blackbox.task[i]; i++) putc_(blackbox.task[i]);
        if (blackbox.cause == BB_HARDFAULT) { puts_("\", HFSR "); put_hex(blackbox.value, 8); }
        else { puts_("\", value "); put_int((int32_t)blackbox.value, 1); }
        puts_(", at "); put_int((int32_t)blackbox.time_ms, 1); puts_(" ms");
        if (blackbox.cause == BB_HARDFAULT) {
            puts_(", PC "); put_hex(blackbox.pc, 8);
            puts_(", LR "); put_hex(blackbox.lr, 8);
            puts_(", CFSR "); put_hex(blackbox.cfsr, 8);
        }
        puts_("\r\n");
        puts_("black box: watchdog last fed at "); put_int((int32_t)blackbox.last_kick_ms, 1);
        puts_(" ms, last alive at "); put_int((int32_t)blackbox.alive_ms, 1);
        puts_(" ms\r\n");
        blackbox.cause = BB_NONE;                /* reported: clear it */
    }
}

/* Printing takes time, and uxTaskGetSystemState() stops the scheduler while it
 * walks the task lists. So the numbers are copied first; what happens while
 * they are printed is not counted. */
static stats_t frozen[MAX_TASKS];
static TaskStatus_t ts[MAX_TASKS + 1];
static configRUN_TIME_COUNTER_TYPE total;
static UBaseType_t n_ts;

void stats_freeze(void)
{
    taskENTER_CRITICAL();
    for (int i = 0; i < MAX_TASKS; i++) frozen[i] = st[i];
    taskEXIT_CRITICAL();
    n_ts = uxTaskGetSystemState(ts, MAX_TASKS + 1, &total);
}

void report_tasks(wait_fn wait)
{
    UBaseType_t n = n_ts;
    room(wait);
    puts_("task     pri  T ms  C us  runs late   R avg   R max   S max"
          "  stack%  CPU %\r\n");
    for (int i = 1; i < n_tasks; i++) {
        stats_t s = frozen[i];
        uint32_t cpu = 0;
        for (UBaseType_t k = 0; k < n; k++)
            if (ts[k].xHandle == handle[i])
                cpu = (uint32_t)((uint64_t)ts[k].ulRunTimeCounter * 1000u / total);
        uint32_t free_b = uxTaskGetStackHighWaterMark(handle[i]) * 4u;
        uint32_t size_b = task_defs[i].stack_words * 4u;
        room(wait);
        puts_(task_defs[i].name);
        int len = 0; while (task_defs[i].name[len]) len++;
        for (int k = len; k < 8; k++) putc_(' ');
        put_int(task_defs[i].prio, 4); put_int(task_defs[i].period_ms, 6);
        put_int((int32_t)task_defs[i].work_us, 6);
        put_int((int32_t)s.n, 6); put_int((int32_t)s.late, 5);
        put_us(s.n ? (uint32_t)(s.r_sum / s.n) : 0, 8); put_us(s.r_max, 8);
        put_us(s.s_max, 8);
        put_int((int32_t)((size_b - free_b) * 100u / size_b), 8);
        put_int((int32_t)(cpu / 10u), 5); putc_('.'); putc_((char)('0' + cpu % 10u));
        puts_("\r\n");
    }
    for (UBaseType_t k = 0; k < n; k++) {
        if (ts[k].uxCurrentPriority == 0) {          /* the idle task */
            uint32_t idle = (uint32_t)((uint64_t)ts[k].ulRunTimeCounter * 1000u / total);
            room(wait);
            puts_("idle "); put_int((int32_t)(idle / 10u), 1); putc_('.');
            putc_((char)('0' + idle % 10u)); puts_(" %, CPU load ");
            put_int((int32_t)((1000u - idle) / 10u), 1); putc_('.');
            putc_((char)('0' + (1000u - idle) % 10u)); puts_(" %\r\n");
        }
    }
}

void report_trace(wait_fn wait)
{
    uint32_t n = trace_n;
    room(wait);
    puts_("trace "); put_int((int32_t)n, 1); puts_(" events, t in counts of 1/");
    put_int((int32_t)SW_PER_US, 1); puts_(" us\r\n");
    for (uint32_t i = 0; i < n; i++) {
        room(wait);
        puts_("T "); put_hex(trace[i].t, 8);
        putc_(' '); put_int(trace[i].kind, 1);
        putc_(' '); put_int(trace[i].task, 1);
        putc_(' '); put_int(trace[i].arg, 1); puts_("\r\n");
    }
    puts_("end of trace\r\n");
}
