/* main.c: RD-1 receiver bench (Lab 17.2). A CRSF receiver on USART3 (PB11),
 * 420,000 baud 8N1, read by interrupt; the 1 kHz loop of Chapter 16 uses the
 * newest channels. Build one of three ways (labs/ch17/sim/run_rx.py does all):
 *
 *   RC_MODE=0  the loop parses the received bytes every 10 ms (Chapter 16's
 *              rc task, 100 Hz)
 *   RC_MODE=1  the loop parses them every 1 ms
 *   RC_MODE=2  the receive interrupt parses each byte as it arrives and
 *              wakes the loop when a frame is complete (what a FreeRTOS
 *              build does with a task notification)
 *
 * For every channel frame it records the latency: from the moment the last
 * byte of the frame was received to the moment the loop had the new
 * channels. A failsafe starts when no good channel frame has come for
 * RC_FS_MS. At 2.05 s of run time it prints a report on USART2.
 */
#include "bsp.h"
#include "crsf.h"

#ifndef RC_MODE
#define RC_MODE 2
#endif
#define RC_FS_MS   300u         /* RD-1 requirement R91                     */
#define REPORT_MS  2050u
#define NLAT       600u

/* registers Chapter 15's regs.h did not need */
#define GPIOB        ((GPIO_t *)0x40020400u)
#define USART3       ((USART_t *)0x40004800u)
#define IRQ_USART3   39
#define RCC_AHB1ENR_GPIOB  (1u << 1)
#define RCC_APB1ENR_USART3 (1u << 18)
#define USART_SR_RXNE  (1u << 5)
#define USART_SR_ORE   (1u << 3)
#define USART_CR1_RE     (1u << 2)
#define USART_CR1_RXNEIE (1u << 5)

static volatile uint32_t ms;                    /* loop ticks since start     */
static volatile uint32_t overruns;

/* ------------------------------------------------ receive ring (modes 0, 1) */
static volatile uint8_t  rx_byte[256];
static volatile uint32_t rx_time[256];          /* stopwatch at reception      */
static volatile uint32_t rx_head, rx_tail, rx_lost;

/* ------------------------------------------------ parser state */
static crsf_parser_t parser;
static crsf_rc_t     rc_new;
static crsf_link_t   link;
static volatile uint32_t isr_frame_ready, isr_frame_t, isr_superseded;

static void rx_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOB;
    RCC->APB1ENR |= RCC_APB1ENR_USART3;
    GPIOB->MODER = (GPIOB->MODER & ~(3u << 22)) | (2u << 22);    /* PB11 alternate */
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~(0xFu << 12)) | (7u << 12); /* AF7 = USART3  */
    USART3->BRR = (F_PCLK1 + 420000u / 2u) / 420000u;  /* 42 MHz: 100 = 6 + 4/16  */
    USART3->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_IPR[IRQ_USART3] = 0x50;   /* above the loop timer (0x60): a byte every 24 us */
    NVIC_ISER[IRQ_USART3 >> 5] = 1u << (IRQ_USART3 & 31);
}

void USART3_IRQHandler(void)
{
    uint32_t sr;
    while ((sr = USART3->SR) & (USART_SR_RXNE | USART_SR_ORE)) {
        uint8_t b = (uint8_t)USART3->DR;          /* reading SR then DR clears both */
        uint32_t t = stopwatch();
        if (sr & USART_SR_ORE) overruns++;
#if RC_MODE == 2
        if (crsf_feed(&parser, b, &rc_new, &link) == CRSF_RC) {
            if (isr_frame_ready) isr_superseded++;
            isr_frame_t = t;
            isr_frame_ready = 1;
        }
#else
        uint32_t h = rx_head;
        if (h - rx_tail < 256u) {
            rx_byte[h & 255u] = b;
            rx_time[h & 255u] = t;
            rx_head = h + 1u;
        } else {
            rx_lost++;
        }
#endif
    }
}

void TIM2_IRQHandler(void)
{
    TIM2->SR = 0;
    ms++;
}

/* ------------------------------------------------ what the loop records */
static uint16_t lat_us10[NLAT];                 /* latency in 0.1 us           */
static uint32_t nlat, frames_used, superseded;
static uint32_t last_good_ms, fs_on_ms, fs_off_ms;
static int failsafe;
static uint16_t ch_us[4];

static void use_frame(uint32_t t_last_byte, const crsf_rc_t *rc)
{
    uint32_t dt = stopwatch() - t_last_byte;      /* stopwatch counts (84 / us)  */
    if (nlat < NLAT) lat_us10[nlat++] = (uint16_t)(dt * 10u / SW_PER_US);
    for (int k = 0; k < 4; k++) ch_us[k] = crsf_to_us(rc->ch[k]);
    frames_used++;
    last_good_ms = ms;
    if (failsafe) { failsafe = 0; fs_off_ms = ms; }
    if (frames_used % 50u == 1u) {                /* a sample of what the pilot sent */
        puts_("C "); put_int((int32_t)ms, 5);
        for (int k = 0; k < 4; k++) { putc_(' '); put_int(ch_us[k], 4); }
        puts_("\r\n");
    }
}

#if RC_MODE != 2
static void poll_receiver(void)                   /* the rc task's job          */
{
    uint32_t got = 0, t_frame = 0;
    while (rx_tail != rx_head) {
        uint32_t i = rx_tail & 255u;
        uint8_t b = rx_byte[i];
        uint32_t t = rx_time[i];
        rx_tail++;
        if (crsf_feed(&parser, b, &rc_new, &link) == CRSF_RC) {
            if (got) superseded++;                /* an older frame never used   */
            got = 1;
            t_frame = t;
        }
    }
    if (got) use_frame(t_frame, &rc_new);
}
#endif

static void report(void)
{
    uint32_t mn = 0xFFFFu, mx = 0, sum = 0;
    for (uint32_t i = 0; i < nlat; i++) {
        if (lat_us10[i] < mn) mn = lat_us10[i];
        if (lat_us10[i] > mx) mx = lat_us10[i];
        sum += lat_us10[i];
    }
    puts_("\r\nREPORT mode "); put_int(RC_MODE, 1);
    puts_("\r\nframes used "); put_int((int32_t)frames_used, 1);
    puts_("\r\nframes never used "); put_int((int32_t)(superseded + isr_superseded), 1);
    puts_("\r\nparser ok "); put_int((int32_t)parser.ok, 1);
    puts_(" crc "); put_int((int32_t)parser.crc_err, 1);
    puts_(" len "); put_int((int32_t)parser.len_err, 1);
    puts_(" range "); put_int((int32_t)parser.range_err, 1);
    puts_(" skipped "); put_int((int32_t)parser.skipped, 1);
    puts_("\r\noverruns "); put_int((int32_t)overruns, 1);
    puts_(" ring lost "); put_int((int32_t)rx_lost, 1);
    puts_("\r\nlatency us min "); put_int((int32_t)(mn / 10u), 1); putc_('.');
    put_int((int32_t)(mn % 10u), 1);
    puts_(" avg "); put_int((int32_t)(sum / nlat / 10u), 1); putc_('.');
    put_int((int32_t)(sum / nlat % 10u), 1);
    puts_(" max "); put_int((int32_t)(mx / 10u), 1); putc_('.');
    put_int((int32_t)(mx % 10u), 1);
    puts_("\r\nfailsafe on "); put_int((int32_t)fs_on_ms, 1);
    puts_(" off "); put_int((int32_t)fs_off_ms, 1);
    puts_("\r\nlink lq "); put_int(link.lq, 1);
    puts_(" rssi -"); put_int(link.rssi1, 1);
    puts_(" snr "); put_int(link.snr, 1);
    puts_("\r\nLAT");
    for (uint32_t i = 0; i < nlat; i++) {
        if (i % 16u == 0u) puts_("\r\nL");
        putc_(' '); put_int(lat_us10[i], 1);
    }
    puts_("\r\nEND\r\n");
}

int main(void)
{
    clock_init();
    uart_init();
    crsf_init(&parser);
    puts_("\r\nRD-1 receiver bench, mode "); put_int(RC_MODE, 1); puts_("\r\n");
    rx_init();
    loop_timer_start(1000u, 0x60);
    uint32_t last_ms = 0;
    for (;;) {
        __asm volatile ("wfi");
#if RC_MODE == 2
        if (isr_frame_ready) {                    /* woken by the receive interrupt */
            crsf_rc_t copy;                       /* copy with interrupts off: the  */
            __asm volatile ("cpsid i");           /* ISR may be writing a new frame */
            copy = rc_new;
            uint32_t t = isr_frame_t;
            isr_frame_ready = 0;
            __asm volatile ("cpsie i");
            use_frame(t, &copy);
        }
#endif
        uint32_t now = ms;
        if (now == last_ms) continue;
        last_ms = now;
#if RC_MODE == 0
        if (now % 10u == 0u) poll_receiver();
#elif RC_MODE == 1
        poll_receiver();
#endif
        if (!failsafe && last_good_ms && now - last_good_ms > RC_FS_MS) {
            failsafe = 1;
            fs_on_ms = now;
            puts_("F on "); put_int((int32_t)now, 1); puts_("\r\n");
        }
        if (now == REPORT_MS) report();
    }
}
