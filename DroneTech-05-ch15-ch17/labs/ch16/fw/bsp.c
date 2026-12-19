/* bsp.c: board support for the RD-1 FreeRTOS bench (Lab 16.1). */
#include "bsp.h"

/* ---------------------------------------------------------------- clock */
static int wait_bits(REG *reg, uint32_t mask, uint32_t value)
{
    for (uint32_t n = 0; n < 100000u; n++)
        if ((*reg & mask) == value) return 1;
    return 0;
}

int clock_init(void)                     /* as Chapter 15: crystal -> PLL    */
{
    FLASH->ACR = FLASH_WS | (1u << 8) | (1u << 9) | (1u << 10);
    if (VOS_SCALE1) { RCC->APB1ENR |= RCC_APB1ENR_PWR; PWR_CR |= 3u << 14; }
    RCC->CR |= RCC_CR_HSEON | (HSE_BYPASS ? RCC_CR_HSEBYP : 0u);
    if (!wait_bits(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY)) return -1;
    RCC->PLLCFGR = PLL_M | (PLL_N << 6) | ((PLL_P / 2u - 1u) << 16)
                 | RCC_PLLCFGR_SRC_HSE | (PLL_Q << 24);
    RCC->CR |= RCC_CR_PLLON;
    if (!wait_bits(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY)) return -2;
    RCC->CFGR = (PPRE(APB1_DIV) << 10) | (PPRE(APB2_DIV) << 13) | 2u;
    if (!wait_bits(&RCC->CFGR, 0xCu, 0x8u)) return -3;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOA | RCC_AHB1ENR_GPIOC | RCC_AHB1ENR_GPIOD;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2 | RCC_APB1ENR_TIM5 | RCC_APB1ENR_USART2;
    TIM5->PSC = 0; TIM5->ARR = 0xFFFFFFFFu;     /* 32-bit free-running stopwatch */
    TIM5->EGR = TIM_EGR_UG; TIM5->CR1 = TIM_CR1_CEN;
    return 0;
}

uint32_t stopwatch(void) { return TIM5->CNT; }

/* A tight loop of two instructions, n times. Its speed is measured once at
 * boot against the stopwatch, so work_us() lasts the same on a board (about
 * 3 cycles per turn) and in Renode (2 instructions per turn). */
__attribute__((noinline)) static void spin(uint32_t n)
{
    __asm volatile ("1: subs %0, %0, #1\n bne 1b" : "+r" (n));
}
static uint32_t spins_per_ms = 56000u;

void work_calibrate(void)
{
    uint32_t t0 = stopwatch();
    spin(200000u);
    uint32_t dt = stopwatch() - t0;                     /* stopwatch counts  */
    spins_per_ms = (uint32_t)(200000ull * SW_PER_US * 1000u / dt);
}

void work_us(uint32_t us)
{
    uint32_t n = (uint32_t)((uint64_t)us * spins_per_ms / 1000u);
    if (n) spin(n);
}

/* ---------------------------------------------------------------- pins, NVIC */
static void pin_af(GPIO_t *g, int pin, uint32_t af)
{
    g->MODER = (g->MODER & ~(3u << 2 * pin)) | (2u << 2 * pin);
    uint32_t shift = 4u * (pin & 7);
    g->AFR[pin >> 3] = (g->AFR[pin >> 3] & ~(0xFu << shift)) | (af << shift);
}

static void nvic_enable(int irq, uint8_t priority)
{
    NVIC_IPR[irq] = priority;
    NVIC_ISER[irq >> 5] = 1u << (irq & 31);
}

void led(int on)
{
    LED_PORT->MODER = (LED_PORT->MODER & ~(3u << 2 * LED_PIN)) | (1u << 2 * LED_PIN);
    LED_PORT->BSRR = (on != LED_ON_LOW) ? 1u << LED_PIN : 1u << (LED_PIN + 16);
}

void loop_timer_start(uint32_t hz, uint8_t priority)
{
    TIM2->PSC = 0;
    TIM2->ARR = F_TIM_APB1 / hz - 1u;           /* 84 MHz / 1 kHz - 1 = 83,999 */
    TIM2->DIER = TIM_DIER_UIE;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0;
    nvic_enable(IRQ_TIM2, priority);
    TIM2->CR1 = TIM_CR1_CEN;
}

/* ---------------------------------------------------------------- UART out */
static volatile uint8_t txbuf[4096];
static volatile uint16_t tx_head, tx_tail;      /* one writer task, the ISR reads */

void uart_init(void)
{
    pin_af(GPIOA, 2, 7);                         /* PA2 = USART2_TX            */
    USART2->BRR = (F_PCLK1 + 115200u / 2u) / 115200u;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE;
    nvic_enable(IRQ_USART2, 0xF0);
}

uint32_t uart_free(void)
{
    return (uint32_t)((tx_tail + sizeof txbuf - tx_head - 1u) % sizeof txbuf);
}

int uart_idle(void) { return tx_head == tx_tail && (USART2->SR & (1u << 6)); }

void putc_(char c)
{
    uint16_t next = (uint16_t)((tx_head + 1u) % sizeof txbuf);
    if (next == tx_tail) return;                 /* full: drop, never wait     */
    txbuf[tx_head] = (uint8_t)c;
    tx_head = next;
    USART2->CR1 |= USART_CR1_TXEIE;
}

void USART2_IRQHandler(void)
{
    if (tx_tail != tx_head) {
        USART2->DR = txbuf[tx_tail];
        tx_tail = (uint16_t)((tx_tail + 1u) % sizeof txbuf);
    } else {
        USART2->CR1 &= ~USART_CR1_TXEIE;
    }
}

void puts_(const char *s) { while (*s) putc_(*s++); }

void put_int(int32_t v, int width)
{
    char d[12]; int n = 0; uint32_t u = v < 0 ? (uint32_t)(-v) : (uint32_t)v;
    do { d[n++] = (char)('0' + u % 10u); u /= 10u; } while (u);
    if (v < 0) d[n++] = '-';
    for (int i = n; i < width; i++) putc_(' ');
    while (n) putc_(d[--n]);
}

void put_us(uint32_t counts, int width)          /* counts -> microseconds, 0.1 */
{
    uint32_t tenths = (counts * 10u + SW_PER_US / 2u) / SW_PER_US;
    put_int((int32_t)(tenths / 10u), width - 2);
    putc_('.');
    putc_((char)('0' + tenths % 10u));
}

void put_hex(uint32_t v, int digits)
{
    puts_("0x");
    for (int i = digits - 1; i >= 0; i--) putc_("0123456789ABCDEF"[(v >> (4 * i)) & 0xFu]);
}

/* ---------------------------------------------------------------- watchdog */
void iwdg_start(uint32_t ms)
{
    DBGMCU_APB1_FZ |= 1u << 12;          /* a debugger halt must not reset it */
    IWDG->KR = 0x5555u;                  /* unlock PR and RLR                 */
    IWDG->PR = 1u;                       /* LSI / 8 = 4 kHz: 0.25 ms a count  */
    IWDG->RLR = ms * 4u - 1u;            /* 100 ms -> 399                     */
    IWDG->KR = 0xCCCCu;                  /* start: from now on it cannot stop */
    IWDG->KR = 0xAAAAu;                  /* load the counter                  */
}

void system_reset(void)
{
    __asm volatile ("dsb");
    SCB_AIRCR = 0x05FA0004u;             /* VECTKEY + SYSRESETREQ             */
    for (;;) { }
}

static uint32_t flags_at_boot;
uint32_t reset_flags(void)
{
    if (flags_at_boot == 0) {
        flags_at_boot = RCC_CSR | 1u;    /* bit 0 marks "read"                */
        RCC_CSR |= RCC_CSR_RMVF;         /* clear for next time               */
    }
    return flags_at_boot & ~1u;
}

/* ---------------------------------------------------------------- black box */
__attribute__((section(".noinit"))) blackbox_t blackbox;

void blackbox_note(uint32_t cause, const char *task, uint32_t value, uint32_t ms)
{
    if (blackbox.magic == BB_MAGIC && blackbox.cause != BB_NONE) return; /* keep first */
    blackbox.cause = cause;
    for (int i = 0; i < 8; i++) blackbox.task[i] = task && *task ? *task++ : 0;
    blackbox.value = value;
    blackbox.time_ms = ms;
    blackbox.magic = BB_MAGIC;
}
