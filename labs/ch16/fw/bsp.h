/* bsp.h: board support for the RD-1 FreeRTOS bench (Lab 16.1).
 *
 * The "driver" layer of Section 16.5: clocks, the debug UART, the 1 kHz loop
 * timer, a stopwatch, the independent watchdog and the black box. Tasks call
 * these functions; only this file touches registers.
 */
#ifndef BSP_H
#define BSP_H
#include <stdint.h>
#include "regs.h"
#include "board.h"

/* Registers Chapter 15's regs.h did not need (RM0090 sections 6, 21; ARMv7-M B3) */
typedef struct { REG KR, PR, RLR, SR; } IWDG_t;
#define IWDG        ((IWDG_t *)0x40003000u)
#define RCC_CSR     (*(REG *)0x40023874u)     /* reset flags, bits 31:25      */
#define RCC_CSR_RMVF       (1u << 24)          /* write 1: clear the flags     */
#define RCC_CSR_PINRSTF    (1u << 26)
#define RCC_CSR_PORRSTF    (1u << 27)
#define RCC_CSR_SFTRSTF    (1u << 28)
#define RCC_CSR_IWDGRSTF   (1u << 29)
#define DBGMCU_APB1_FZ (*(REG *)0xE0042008u)  /* bit 12: stop IWDG when halted */
#define SCB_AIRCR   (*(REG *)0xE000ED0Cu)
#define SCB_CCR     (*(REG *)0xE000ED14u)     /* bit 4: trap divide by zero   */
#define SCB_CFSR    (*(REG *)0xE000ED28u)
#define SCB_HFSR    (*(REG *)0xE000ED2Cu)

/* ---------------------------------------------------------------- clock, time */
int clock_init(void);
uint32_t stopwatch(void);                  /* TIM5 count, F_TIM_APB1 per second */
#define SW_PER_US (F_TIM_APB1 / 1000000u)  /* 84 counts per microsecond (Disco) */
void work_calibrate(void);
void work_us(uint32_t us);                 /* stands in for real computation    */
void loop_timer_start(uint32_t hz, uint8_t priority);   /* TIM2 interrupt       */

/* ---------------------------------------------------------------- debug UART */
void uart_init(void);
uint32_t uart_free(void);                  /* bytes free in the send buffer    */
int  uart_idle(void);
void puts_(const char *s);
void putc_(char c);
void put_int(int32_t v, int width);
void put_us(uint32_t counts, int width);   /* stopwatch counts as "123.4"      */
void put_hex(uint32_t v, int digits);

/* ---------------------------------------------------------------- watchdog */
void iwdg_start(uint32_t ms);              /* LSI 32 kHz / 8: 4 counts per ms  */
static inline void iwdg_kick(void) { IWDG->KR = 0xAAAAu; }
void system_reset(void);                   /* software reset (AIRCR)           */
uint32_t reset_flags(void);                /* RCC_CSR at boot, then cleared    */

/* ---------------------------------------------------------------- black box
 * A note kept in .noinit RAM: written just before a reset that the firmware
 * sees coming, read at the next boot. */
enum { BB_NONE, BB_STARVED, BB_DEADLINE, BB_HARDFAULT, BB_STACK, BB_ASSERT };
typedef struct {
    uint32_t magic;            /* BB_MAGIC when the note is valid          */
    uint32_t boots;            /* boots since power-on                     */
    uint32_t cause;            /* BB_...                                   */
    char     task[8];          /* the task involved                        */
    uint32_t value;            /* ms late, line number, ...                */
    uint32_t time_ms;          /* when, since boot                         */
    uint32_t pc, lr, cfsr;     /* for a fault                              */
    uint32_t last_kick_ms;     /* the watchdog was last fed at ...         */
    uint32_t alive_ms;         /* the rate loop last ran at ...            */
} blackbox_t;
#define BB_MAGIC 0xB1ACB0C5u
extern blackbox_t blackbox;
void blackbox_note(uint32_t cause, const char *task, uint32_t value, uint32_t ms);

void led(int on);
#endif
