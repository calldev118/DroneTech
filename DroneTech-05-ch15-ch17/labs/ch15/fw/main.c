/* main.c: RD-1 bench firmware for Chapter 15 (Lab 15.1).
 *
 * STM32F405/407 at 168 MHz, written at register level (no HAL). Every
 * millisecond TIM2 starts a 15-byte SPI read of an ICM-42688-P IMU by DMA.
 * When the DMA finishes, the main loop scales and filters the sample, mixes a
 * simple rate damper into four motor values and builds the DShot600 buffer
 * that TIM1 would send to the ESCs. A report goes out on USART2 (PA2, 115200
 * baud) through a ring buffer emptied by the TXE interrupt, so printing never
 * stalls the loop. Runs on a board or in Renode (labs/ch15/sim/run_bench.py).
 */
#include <stdint.h>
#include "regs.h"
#include "icm42688.h"
#include "dshot.h"
#include "board.h"

/* Clocks (F_HCLK, F_PCLK1, F_TIM_APB1, F_TIM_APB2) come from board.h */
#ifndef LOOP_HZ
#define LOOP_HZ          1000u        /* make EXTRA=-DLOOP_HZ=8000u to try 8 kHz */
#endif
#define DSHOT_HZ       600000u        /* DShot600                             */
#define REPORT_EVERY      250u        /* samples between reports              */
#define RUN_SAMPLES      1000u        /* after this many, print the summary   */

#define CS_LOW()  (GPIOA->BSRR = 1u << (4 + 16))   /* PA4: IMU chip select   */
#define CS_HIGH() (GPIOA->BSRR = 1u << 4)

/* ------------------------------------------------------------ clock */
static int wait_bits(REG *reg, uint32_t mask, uint32_t value)
{
    for (uint32_t n = 0; n < 100000u; n++)
        if ((*reg & mask) == value) return 1;
    return 0;                                  /* timed out: never wait forever */
}

static int clock_init(void)                    /* crystal -> PLL -> F_HCLK      */
{
    FLASH->ACR = FLASH_WS | (1u << 8) | (1u << 9) | (1u << 10); /* wait states, prefetch, caches */
    if (VOS_SCALE1) { RCC->APB1ENR |= RCC_APB1ENR_PWR; PWR_CR |= 3u << 14; }  /* full core voltage */
    RCC->CR |= RCC_CR_HSEON | (HSE_BYPASS ? RCC_CR_HSEBYP : 0u);
    if (!wait_bits(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY)) return -1;
    /* Disco: VCO = 8 MHz / M x N = 336 MHz; SYSCLK = VCO / P = 168 MHz; USB = VCO / Q = 48 MHz */
    RCC->PLLCFGR = PLL_M | (PLL_N << 6) | ((PLL_P / 2u - 1u) << 16) | RCC_PLLCFGR_SRC_HSE | (PLL_Q << 24);
    RCC->CR |= RCC_CR_PLLON;
    if (!wait_bits(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY)) return -2;
    RCC->CFGR = (PPRE(APB1_DIV) << 10) | (PPRE(APB2_DIV) << 13) | 2u;  /* bus dividers, SW = PLL */
    if (!wait_bits(&RCC->CFGR, 0xCu, 0x8u)) return -3;   /* SWS says: PLL */
    return 0;
}

/* ------------------------------------------------------------ pins, NVIC */
static void pin_mode(GPIO_t *g, int pin, uint32_t mode)  /* 1 output, 2 alternate */
{
    g->MODER = (g->MODER & ~(3u << 2 * pin)) | (mode << 2 * pin);
    g->OSPEEDR |= 3u << 2 * pin;
}

static void pin_af(GPIO_t *g, int pin, uint32_t af)
{
    pin_mode(g, pin, 2u);
    uint32_t shift = 4u * (pin & 7);
    g->AFR[pin >> 3] = (g->AFR[pin >> 3] & ~(0xFu << shift)) | (af << shift);
}

static void nvic_enable(int irq, uint8_t priority)  /* lower number = more urgent */
{
    NVIC_IPR[irq] = priority;                       /* STM32 uses the top 4 bits */
    NVIC_ISER[irq >> 5] = 1u << (irq & 31);
}

/* ------------------------------------------------------------ UART out */
static volatile uint8_t txbuf[2048];
static volatile uint16_t tx_head, tx_tail;          /* main writes head, ISR tail */
static volatile uint32_t tx_dropped;

static void uart_init(void)
{
    pin_af(GPIOA, 2, 7);                            /* PA2 = USART2_TX (AF7) */
    /* Disco: USARTDIV = 42 MHz / (16 x 115,200) = 22.786 -> 22 + 13/16: 115,068 baud */
    USART2->BRR = (F_PCLK1 + 115200u / 2u) / 115200u;   /* = 16 x USARTDIV, rounded */
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE;
    nvic_enable(IRQ_USART2, 0xF0);                  /* least urgent           */
}

static void putc_(char c)
{
    uint16_t next = (uint16_t)((tx_head + 1u) % sizeof txbuf);
    if (next == tx_tail) { tx_dropped++; return; }  /* full: drop, never wait */
    txbuf[tx_head] = (uint8_t)c;
    tx_head = next;
    USART2->CR1 |= USART_CR1_TXEIE;                 /* wake the sender        */
}

void USART2_IRQHandler(void)                        /* one byte per interrupt */
{
    if (tx_tail != tx_head) {
        USART2->DR = txbuf[tx_tail];
        tx_tail = (uint16_t)((tx_tail + 1u) % sizeof txbuf);
    } else {
        USART2->CR1 &= ~USART_CR1_TXEIE;            /* nothing left to send   */
    }
}

static void puts_(const char *s) { while (*s) putc_(*s++); }

static void put_int(int32_t v, int width)           /* right-aligned decimal  */
{
    char d[12]; int n = 0; uint32_t u = v < 0 ? (uint32_t)(-v) : (uint32_t)v;
    do { d[n++] = (char)('0' + u % 10u); u /= 10u; } while (u);
    if (v < 0) d[n++] = '-';
    for (int i = n; i < width; i++) putc_(' ');
    while (n) putc_(d[--n]);
}

static void put_fix(float x, int width, int decimals) /* fixed-point print    */
{
    int32_t scale = 1; for (int i = 0; i < decimals; i++) scale *= 10;
    int32_t v = (int32_t)(x * (float)scale + (x < 0 ? -0.5f : 0.5f));
    int32_t whole = v / scale, frac = v < 0 ? -(v % scale) : v % scale;
    int w = width - decimals - 1;
    if (v < 0 && whole == 0) { for (int i = 2; i < w; i++) putc_(' '); puts_("-0"); }
    else put_int(whole, w);
    putc_('.');
    for (int32_t s = scale / 10; s > 0; s /= 10) { putc_((char)('0' + frac / s)); frac %= s; }
}

static void put_hex(uint32_t v, int digits)
{
    puts_("0x");
    for (int i = digits - 1; i >= 0; i--) putc_("0123456789ABCDEF"[(v >> (4 * i)) & 0xFu]);
}

/* ------------------------------------------------------------ SPI and IMU */
#ifdef SPI_SLOW                 /* make EXTRA=-DSPI_SLOW: for a 24 MHz logic analyser */
#define SPI_BR (5u << 3)        /* APB2 / 64: 1.31 MHz on the Discovery            */
#else
#define SPI_BR SPI_CR1_BR_DIV8  /* APB2 / 8: 10.5 MHz                              */
#endif
static void spi_init(void)
{
    pin_af(GPIOA, 5, 5); pin_af(GPIOA, 6, 5); pin_af(GPIOA, 7, 5); /* SCK MISO MOSI */
    pin_mode(GPIOA, 4, 1u); CS_HIGH();                             /* PA4 = CS     */
    /* master, mode 3 (CPOL = CPHA = 1), APB2 / 8 (disco: 84 / 8 = 10.5 MHz), software CS */
    SPI1->CR1 = SPI_CR1_MSTR | SPI_BR | SPI_CR1_CPOL | SPI_CR1_CPHA
              | SPI_CR1_SSM | SPI_CR1_SSI;
    SPI1->CR1 |= SPI_CR1_SPE;
}

static uint8_t spi_xfer(uint8_t out)        /* polling: used only at start-up */
{
    while (!(SPI1->SR & SPI_SR_TXE)) { }
    SPI1->DR = out;
    while (!(SPI1->SR & SPI_SR_RXNE)) { }
    return (uint8_t)SPI1->DR;
}

static uint8_t imu_read(uint8_t reg)
{
    CS_LOW(); spi_xfer(ICM_READ | reg); uint8_t v = spi_xfer(0); CS_HIGH();
    return v;
}

static void imu_write(uint8_t reg, uint8_t value)
{
    CS_LOW(); spi_xfer(reg); spi_xfer(value); CS_HIGH();
}

static void delay_us(uint32_t us)           /* TIM5 counts at F_TIM_APB1 (disco: 84 MHz) */
{
    uint32_t t0 = TIM5->CNT;
    while (TIM5->CNT - t0 < us * (F_TIM_APB1 / 1000000u)) { }
}

static int imu_init(void)
{
    imu_write(ICM_DEVICE_CONFIG, 0x01);     /* soft reset                     */
    delay_us(1000);
    uint8_t who = imu_read(ICM_WHO_AM_I);
    puts_("WHO_AM_I "); put_hex(who, 2);
    if (who != ICM_WHO_AM_I_VALUE) { puts_(" wrong: check wiring and SPI mode\r\n"); return -1; }
    puts_(" = ICM-42688-P\r\n");
    imu_write(ICM_GYRO_CONFIG0, (0u << 5) | ICM_ODR_1KHZ);  /* +/-2000 deg/s, 1 kHz */
    imu_write(ICM_ACCEL_CONFIG0, (0u << 5) | ICM_ODR_1KHZ); /* +/-16 g, 1 kHz       */
    imu_write(ICM_PWR_MGMT0, 0x0F);         /* gyro and accel on, low-noise   */
    delay_us(300);                          /* datasheet: wait 200 us         */
    return 0;
}

/* The DMA reads 15 bytes: the command byte's echo, then 14 data bytes. */
static uint8_t imu_tx[15] = { ICM_READ | ICM_TEMP_DATA1 };
static volatile uint8_t imu_rx[15];        /* in SRAM: DMA cannot reach CCM */

static void imu_dma_start(void)
{
    DMA_Stream_t *rx = &DMA2->S[0], *tx = &DMA2->S[3];   /* SPI1: channel 3 */
    DMA2->LIFCR = DMA_LIFCR_S0_ALL | DMA_LIFCR_S3_ALL;
    rx->CR = DMA_CR_CHSEL(3) | DMA_CR_MINC | DMA_CR_TCIE;          /* SPI -> RAM */
    rx->PAR = (uint32_t)&SPI1->DR; rx->M0AR = (uint32_t)imu_rx; rx->NDTR = 15;
    tx->CR = DMA_CR_CHSEL(3) | DMA_CR_MINC | DMA_CR_DIR_M2P;       /* RAM -> SPI */
    tx->PAR = (uint32_t)&SPI1->DR; tx->M0AR = (uint32_t)imu_tx; tx->NDTR = 15;
    CS_LOW();
    SPI1->CR2 = SPI_CR2_RXDMAEN;           /* receive side first ...          */
    rx->CR |= DMA_CR_EN;
    tx->CR |= DMA_CR_EN;
    SPI1->CR2 |= SPI_CR2_TXDMAEN;          /* ... then let the bytes go out   */
}

/* ------------------------------------------------------------ the loop */
static volatile uint32_t t_tick, last_tick, period_min = ~0u, period_max;
static volatile uint32_t overruns, ticks;
static volatile uint8_t busy, sample_ready;
static volatile uint32_t started;           /* samples started so far      */
#define TL_FIRST 100u                      /* timeline: samples 100 to 107 */
static volatile uint32_t timeline[8][4];   /* tick, DMA done, work start, end */
#define TL(k, i, v) do { uint32_t j = (k) - TL_FIRST; if (j < 8u) timeline[j][i] = (v); } while (0)

void TIM2_IRQHandler(void)                 /* 1 kHz: start a sample */
{
    TIM2->SR = ~TIM_SR_UIF;                /* clear the flag (write 0 to clear) */
    uint32_t now = TIM5->CNT;
    if (ticks++) {
        uint32_t p = now - last_tick;
        if (p < period_min) period_min = p;
        if (p > period_max) period_max = p;
    }
    last_tick = now;
    if (busy) { overruns++; return; }      /* last sample not finished: skip */
    busy = 1;
    t_tick = now;
    TL(started, 0, now);
    started++;
    imu_dma_start();
}

void DMA2_Stream0_IRQHandler(void)         /* all 15 bytes are in RAM */
{
    if (DMA2->LISR & DMA_LISR_TCIF0) {
        TL(started - 1u, 1, TIM5->CNT);
        DMA2->LIFCR = DMA_LIFCR_S0_ALL | DMA_LIFCR_S3_ALL;
        while (SPI1->SR & SPI_SR_BSY) { }  /* last bit out before CS goes high */
        CS_HIGH();
        SPI1->CR2 = 0;
        sample_ready = 1;
    }
}

static volatile uint32_t ms;
void SysTick_Handler(void) { ms++; }

static void wait_for_sample(void)
{
    __asm volatile ("cpsid i");            /* no interrupt between test and sleep */
    while (!sample_ready) {
        __asm volatile ("wfi");            /* a pending interrupt still wakes us  */
        __asm volatile ("cpsie i\n isb\n cpsid i"); /* let it run, test again   */
    }
    sample_ready = 0;
    __asm volatile ("cpsie i");
}

typedef struct { float t, ax, ay, az, gx, gy, gz; } imu_t;

static int16_t be16(const volatile uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }

static void imu_scale(const volatile uint8_t *d, imu_t *s)   /* raw -> units */
{
    s->t  = be16(d + 0) / ICM_TEMP_LSB_PER_C + 25.0f;
    s->ax = be16(d + 2) / ICM_ACCEL_LSB_PER_G;
    s->ay = be16(d + 4) / ICM_ACCEL_LSB_PER_G;
    s->az = be16(d + 6) / ICM_ACCEL_LSB_PER_G;
    s->gx = be16(d + 8) / ICM_GYRO_LSB_PER_DPS;
    s->gy = be16(d + 10) / ICM_GYRO_LSB_PER_DPS;
    s->gz = be16(d + 12) / ICM_GYRO_LSB_PER_DPS;
}

static uint16_t clamp_dshot(float v)
{
    if (v < 48.0f) return 48;
    if (v > 2047.0f) return 2047;
    return (uint16_t)(v + 0.5f);
}

static uint16_t dshot_buf[DSHOT_SLOTS * MOTORS];  /* TIM1's DMA burst source */

/* DShot out on TIM1 CH1-4 = PA8-PA11 (AF1). At every update event (each
 * bit time) TIM1 asks DMA2 stream 5 (channel 6, TIM1_UP) for a burst of four
 * half-words, which DMAR writes into CCR1..CCR4: one slot of all four frames.
 * BENCH ONLY: watch these pins with a logic analyser. Never connect ESCs
 * with propellers to a bench firmware. */
static void dshot_init(uint32_t arr)
{
    for (int p = 8; p <= 11; p++) pin_af(GPIOA, p, 1);
    TIM1->PSC = 0; TIM1->ARR = arr;
    TIM1->CCMR1 = TIM_OC_PWM1_PRE | (TIM_OC_PWM1_PRE << 8);    /* CH1, CH2 */
    TIM1->CCMR2 = TIM_OC_PWM1_PRE | (TIM_OC_PWM1_PRE << 8);    /* CH3, CH4 */
    TIM1->CCER = TIM_CCER_ALL4;
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->DCR = (3u << 8) | (0x34u / 4u);     /* burst of 4 from CCR1 (offset 0x34) */
    TIM1->DIER = TIM_DIER_UDE;                /* DMA request at each update   */
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

static void dshot_send(const uint16_t *buf)
{
    DMA_Stream_t *st = &DMA2->S[5];
    if (st->CR & DMA_CR_EN) return;           /* last frame still going: skip */
    DMA2->HIFCR = DMA_HIFCR_S5_ALL;
    st->CR = DMA_CR_CHSEL(6) | DMA_CR_MINC | DMA_CR_DIR_M2P
           | DMA_CR_PSIZE16 | DMA_CR_MSIZE16;
    st->PAR = (uint32_t)&TIM1->DMAR; st->M0AR = (uint32_t)buf;
    st->NDTR = DSHOT_SLOTS * MOTORS;          /* 72 half-words: 30 us of frame */
    st->CR |= DMA_CR_EN;
}

int main(void)
{
    int clk = clock_init();
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOA | RCC_AHB1ENR_GPIOC | RCC_AHB1ENR_GPIOD | RCC_AHB1ENR_DMA2;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2 | RCC_APB1ENR_TIM5 | RCC_APB1ENR_USART2;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1 | RCC_APB2ENR_TIM1;
    (void)RCC->APB2ENR;                       /* let the enables settle (errata) */

    TIM5->PSC = 0; TIM5->ARR = 0xFFFFFFFFu;   /* free-running stopwatch (84 MHz) */
    TIM5->EGR = TIM_EGR_UG; TIM5->CR1 = TIM_CR1_CEN;
    DEMCR |= 1u << 24; DWT_CYCCNT = 0; DWT_CTRL |= 1u;   /* cycle counter on */

    SYSTICK->LOAD = F_HCLK / 1000u - 1u;      /* 1 ms tick */
    SYSTICK->VAL = 0;
    SCB_SHPR3 = (SCB_SHPR3 & 0x00FFFFFFu) | (0xF0u << 24);
    SYSTICK->CTRL = 7u;                       /* CPU clock, interrupt, enable */

    pin_mode(LED_PORT, LED_PIN, 1u);          /* the board's LED (board.h)      */
    uart_init();
    puts_("\r\nRD-1 bench firmware (Chapter 15) on " BOARD_NAME "\r\nclock ");
    if (clk == 0) { put_int((int32_t)(F_HCLK / 1000000u), 1); puts_(" MHz from PLL\r\n"); }
    else puts_("FAILED, running on 16 MHz HSI\r\n");
    spi_init();
    if (imu_init() != 0) for (;;) { }

    const uint32_t t1h = F_TIM_APB2 / DSHOT_HZ * 3u / 4u;        /* 75 %   */
    const uint32_t t0h = F_TIM_APB2 / DSHOT_HZ * 3u / 8u;        /* 37.5 % */
    dshot_init(F_TIM_APB2 / DSHOT_HZ - 1u);                      /* 280 counts */

    TIM2->PSC = 0; TIM2->ARR = F_TIM_APB1 / LOOP_HZ - 1u;        /* 1 kHz      */
    TIM2->EGR = TIM_EGR_UG; TIM2->SR = 0; TIM2->DIER = TIM_DIER_UIE;
    nvic_enable(IRQ_DMA2_STREAM0, 0x10);      /* most urgent: free the SPI bus */
    nvic_enable(IRQ_TIM2, 0x20);
    TIM2->CR1 = TIM_CR1_CEN;

    const float alpha = 0.3345f;              /* first-order low-pass, 80 Hz at 1 kHz */
    imu_t s, f = { 0 };
    uint32_t n = 0, work_max = 0, work_sum = 0, proc_max = 0, cyc_max = 0;
    uint16_t motor[MOTORS];

    for (;;) {
        wait_for_sample();
        uint32_t t0 = TIM5->CNT, c0 = DWT_CYCCNT;
        imu_scale(imu_rx + 1, &s);
        f.gx += alpha * (s.gx - f.gx);         /* filter the rates */
        f.gy += alpha * (s.gy - f.gy);
        f.gz += alpha * (s.gz - f.gz);
        float roll = 2.0f * f.gx;              /* a rate damper, not yet a controller */
        motor[0] = clamp_dshot(1000.0f + roll);  /* front right */
        motor[1] = clamp_dshot(1000.0f - roll);  /* rear left   */
        motor[2] = clamp_dshot(1000.0f - roll);  /* front left  */
        motor[3] = clamp_dshot(1000.0f + roll);  /* rear right  */
        dshot_fill(dshot_buf, motor, (uint16_t)t0h, (uint16_t)t1h);
        dshot_send(dshot_buf);                 /* DMA sends it; done in 30 us */
        uint32_t t1 = TIM5->CNT, c1 = DWT_CYCCNT;
        TL(started - 1u, 2, t0); TL(started - 1u, 3, t1);
        busy = 0;

        uint32_t work = t1 - t_tick;           /* tick to motors ready */
        if (work > work_max) work_max = work;
        work_sum += work;
        if (t1 - t0 > proc_max) proc_max = t1 - t0;
        if (c1 - c0 > cyc_max) cyc_max = c1 - c0;
        n++;
        if (n % REPORT_EVERY == 0) {
            put_int((int32_t)(n * 1000u / LOOP_HZ), 5); puts_(" ms  gyro");
            put_fix(s.gx, 8, 2); put_fix(s.gy, 7, 2); put_fix(s.gz, 7, 2);
            puts_(" dps  acc"); put_fix(s.ax, 6, 2); put_fix(s.ay, 6, 2); put_fix(s.az, 6, 2);
            puts_(" g "); put_fix(s.t, 5, 1); puts_(" C  m1 "); put_int(motor[0], 4);
            puts_("\r\n");
        }
        if (n == RUN_SAMPLES) {
            puts_("period min/max ");
            const float tpu = F_TIM_APB1 / 1e6f;        /* TIM5 ticks per us */
            put_fix(period_min / tpu, 7, 2); put_fix(period_max / tpu, 8, 2);
            puts_(" us\r\ntick to motors avg/max ");
            put_fix(work_sum / (float)n / tpu, 6, 2); put_fix(work_max / tpu, 6, 2);
            puts_(" us\r\nprocessing max "); put_fix(proc_max / tpu, 5, 2);
            puts_(" us, DWT cycles "); put_int((int32_t)cyc_max, 1);
            puts_("\r\noverruns "); put_int((int32_t)overruns, 1);
            puts_("  uart dropped "); put_int((int32_t)tx_dropped, 1);
            puts_("  systick ms "); put_int((int32_t)ms, 1);
            puts_("\r\nDShot600: TIM1 ARR "); put_int((int32_t)TIM1->ARR, 1);
            puts_(" T0H "); put_int((int32_t)t0h, 1); puts_(" T1H "); put_int((int32_t)t1h, 1);
            puts_("\r\n");
            for (int m = 0; m < MOTORS; m++) {
                puts_("m"); put_int(m + 1, 1); puts_(" value "); put_int(motor[m], 4);
                puts_(" frame "); put_hex(dshot_frame(motor[m], 0), 4); puts_(" CCR");
                for (int b = 0; b < DSHOT_SLOTS; b++) { putc_(' '); put_int(dshot_buf[b * MOTORS + m], 1); }
                puts_("\r\n");
            }
            for (int k = 0; k < 8; k++) {                 /* in TIM5 ticks (disco: 1/84 us) */
                puts_("tl "); put_int((int32_t)(TL_FIRST + k), 1);
                for (int i = 0; i < 4; i++) { putc_(' '); put_int((int32_t)(timeline[k][i] - timeline[0][0]), 1); }
                puts_("\r\n");
            }
            puts_("END\r\n");
        }
        if (n % 500u == 0) LED_PORT->ODR ^= 1u << LED_PIN;  /* blink at 1 Hz */
    }
}
