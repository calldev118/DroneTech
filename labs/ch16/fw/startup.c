/* startup.c: reset and vector table for the RD-1 FreeRTOS bench (Lab 16.1).
 *
 * Same job as Chapter 15's startup.c, plus the three exceptions FreeRTOS uses
 * (SVC starts the first task, PendSV switches tasks, SysTick is the tick) and a
 * HardFault handler that saves where the crash happened before the watchdog
 * resets the chip (Section 16.6).
 */
#include <stdint.h>
#include "regs.h"

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
int main(void);
void fault_record(uint32_t *frame);            /* bsp.c: saves PC, LR, CFSR    */

void Default_Handler(void) { for (;;) { } }

/* On a fault the core has pushed R0-R3, R12, LR, PC, xPSR onto the stack that
 * was in use. Bit 2 of LR (EXC_RETURN) says which one: MSP or PSP. */
__attribute__((naked)) void HardFault_Handler(void)
{
    __asm volatile (
        "tst lr, #4      \n"
        "ite eq          \n"
        "mrseq r0, msp   \n"
        "mrsne r0, psp   \n"
        "b fault_record  \n");
}

#define WEAK __attribute__((weak, alias("Default_Handler")))
void SVC_Handler(void) WEAK;
void PendSV_Handler(void) WEAK;
void SysTick_Handler(void) WEAK;
void TIM2_IRQHandler(void) WEAK;
void USART2_IRQHandler(void) WEAK;

void Reset_Handler(void)
{
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;      /* .data: copy initial values      */
    for (dst = &_sbss; dst < &_ebss; ) *dst++ = 0; /* .bss: zero (.noinit is kept) */
    SCB_CPACR |= (0xFu << 20);                  /* FPU on                          */
    __asm volatile ("dsb\n isb");
    main();
    for (;;) { }
}

#define IRQ(n) (16 + (n))
__attribute__((section(".isr_vector"), used))
void (*const vector_table[16 + 82])(void) = {
    [0] = (void (*)(void))&_estack,
    [1] = Reset_Handler,
    [2] = Default_Handler,                      /* NMI                             */
    [3] = HardFault_Handler,
    [4 ... 10] = Default_Handler,               /* MemManage, BusFault, UsageFault */
    [11] = SVC_Handler,                         /* FreeRTOS: start first task      */
    [12 ... 13] = Default_Handler,
    [14] = PendSV_Handler,                      /* FreeRTOS: context switch        */
    [15] = SysTick_Handler,                     /* FreeRTOS: 1 ms tick             */
    [IRQ(0) ... IRQ(81)] = Default_Handler,
    [IRQ(IRQ_TIM2)] = TIM2_IRQHandler,
    [IRQ(IRQ_USART2)] = USART2_IRQHandler,
};
