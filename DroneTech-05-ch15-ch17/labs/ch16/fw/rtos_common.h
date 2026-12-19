/* rtos_common.h: what the flight skeleton and the Pathfinder replay share:
 * task tables, timing statistics, the trace recorder and the reports. */
#ifndef RTOS_COMMON_H
#define RTOS_COMMON_H
#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"
#include "bsp.h"

#define MAX_TASKS 8

typedef struct {
    const char *name;
    uint8_t  prio;             /* 7 = most urgent                         */
    uint16_t period_ms;        /* 0: started by an interrupt              */
    uint32_t work_us;          /* time budget of one job                  */
    uint16_t stack_words;
} task_def_t;

typedef struct {               /* one task's timing, in stopwatch counts  */
    uint32_t n, late;          /* jobs done, deadlines missed             */
    uint32_t r_min, r_max;     /* response: release to end of job         */
    uint64_t r_sum;
    uint32_t s_max;            /* start latency: release to start of job  */
    uint32_t p_min, p_max;     /* start-to-start period                   */
    uint32_t last_start;
} stats_t;

extern const task_def_t *task_defs;
extern int n_tasks;
extern TaskHandle_t handle[MAX_TASKS];
extern stats_t st[MAX_TASKS];
extern volatile TickType_t beat[MAX_TASKS];     /* tick of each task's last job */
extern volatile uint8_t switched_from[MAX_TASKS];

void tasks_create(const task_def_t *defs, int n, const TaskFunction_t fn[]);
uint32_t tick_release(TickType_t tick);         /* stopwatch time of a tick  */
void job_begin(int id, uint32_t release);
void job_end(int id, uint32_t release);
static inline uint32_t ms_now(void) { return (uint32_t)xTaskGetTickCount(); }

/* Trace: who ran when, as the kernel switched tasks (Figures 16.x) */
enum { EV_RUN, EV_RELEASE, EV_END, EV_WAIT, EV_LOCK, EV_UNLOCK, EV_PRIO, EV_ISR };
extern volatile TickType_t trace_at;              /* tick hook starts the trace */
void trace_start(void);
void trace_stop(void);
int  trace_active(void);
void trace_mark(uint8_t kind, uint8_t task, uint16_t arg);       /* from a task */
void trace_mark_at(uint32_t t, uint8_t kind, uint8_t task, uint16_t arg);
void trace_mark_isr(uint8_t kind, uint8_t task, uint16_t arg);   /* from an ISR */

/* Reports on the UART; wait() is called whenever the send buffer is nearly full */
typedef void (*wait_fn)(void);
void wait_task(void);           /* telemetry task: sleep 1 ms                    */
void wait_spin(void);           /* scheduler stopped: spin until there is room   */
void boot_report(int clock_ok);
void stats_freeze(void);        /* copy the statistics before printing them      */
void report_tasks(wait_fn wait);
void report_trace(wait_fn wait);
#endif
