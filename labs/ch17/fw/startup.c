/* startup.c: reset and vector table for the RD-1 receiver bench (Lab 17.2).
 * Chapter 16's startup.c with the receiver's USART3 interrupt added and the
 * FreeRTOS exceptions and black box left out (this bench runs without the
 * kernel; a fault just stops it, and run_rx.py reports a missing report).
 */
#include <stdint.h>
#include "regs.h"

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
int main(void);
void Default_Handler(void) { for (;;) { } }

#define WEAK __attribute__((weak, alias("Default_Handler")))
void TIM2_IRQHandler(void) WEAK;
void USART2_IRQHandler(void) WEAK;
void USART3_IRQHandler(void) WEAK;

void Reset_Handler(void)
{
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; ) *dst++ = 0;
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
    [2] = Default_Handler,
    [3] = Default_Handler,                      /* HardFault                       */
    [4 ... 15] = Default_Handler,
    [IRQ(0) ... IRQ(81)] = Default_Handler,
    [IRQ(IRQ_TIM2)] = TIM2_IRQHandler,
    [IRQ(IRQ_USART2)] = USART2_IRQHandler,
    [IRQ(39)] = USART3_IRQHandler,
};
