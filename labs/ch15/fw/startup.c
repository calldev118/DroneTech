/* startup.c: what runs before main() on a Cortex-M4.
 *
 * At reset the core reads two words from address 0: the initial stack pointer
 * and the address of Reset_Handler. The rest of the table holds the address of
 * each exception and interrupt handler. Reset_Handler copies initialised data
 * from flash to RAM, zeroes the rest, switches the FPU on and calls main().
 */
#include <stdint.h>
#include "regs.h"

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
int main(void);

void Default_Handler(void) { for (;;) { } }   /* an unexpected interrupt stops here */
void HardFault_Handler(void) { for (;;) { } } /* a crash: see Section 15.6         */

/* Handlers the application may define; until then they point at Default_Handler. */
#define WEAK __attribute__((weak, alias("Default_Handler")))
void SysTick_Handler(void) WEAK;
void TIM2_IRQHandler(void) WEAK;
void USART2_IRQHandler(void) WEAK;
void DMA2_Stream0_IRQHandler(void) WEAK;

void Reset_Handler(void)
{
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;      /* .data: copy initial values      */
    for (dst = &_sbss; dst < &_ebss; ) *dst++ = 0; /* .bss: zero                   */
    SCB_CPACR |= (0xFu << 20);                  /* CP10, CP11 full access: FPU on  */
    __asm volatile ("dsb\n isb");
    main();
    for (;;) { }
}

#define IRQ(n) (16 + (n))                       /* table index of interrupt n      */
__attribute__((section(".isr_vector"), used))
void (*const vector_table[16 + 82])(void) = {
    [0] = (void (*)(void))&_estack,             /* initial stack pointer           */
    [1] = Reset_Handler,
    [2] = Default_Handler,                      /* NMI                             */
    [3] = HardFault_Handler,
    [4 ... 14] = Default_Handler,               /* MemManage ... PendSV            */
    [15] = SysTick_Handler,
    [IRQ(0) ... IRQ(81)] = Default_Handler,
    [IRQ(IRQ_TIM2)] = TIM2_IRQHandler,
    [IRQ(IRQ_USART2)] = USART2_IRQHandler,
    [IRQ(IRQ_DMA2_STREAM0)] = DMA2_Stream0_IRQHandler,
};
