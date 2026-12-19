/* main.c: RD-1 FreeRTOS bench (Lab 16.1). Board set-up, then the kernel. */
#include "rtos_common.h"

void flight_start(void);
void pathfinder_start(void);

int main(void)
{
    int clk = clock_init();
    uart_init();
    work_calibrate();
    boot_report(clk);
#ifdef PATHFINDER
    pathfinder_start();
#else
    flight_start();
#endif
    vTaskStartScheduler();             /* never returns */
    for (;;) { }
}
