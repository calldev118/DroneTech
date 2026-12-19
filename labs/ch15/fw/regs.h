/* regs.h: the STM32F405/407 registers used by the RD-1 bench firmware.
 *
 * Every peripheral is a block of 32-bit registers at a fixed address (RM0090,
 * the STM32F4 reference manual, section 2.3 "Memory map"). A struct laid out
 * like the block, placed at the block's address, lets C read and write them by
 * name. `volatile` tells the compiler that each access really happens, in order.
 * labs/ch15/check/svd_check.py checks every address below against ST's SVD file.
 */
#ifndef REGS_H
#define REGS_H
#include <stdint.h>

#define REG volatile uint32_t

typedef struct { REG ACR, KEYR, OPTKEYR, SR, CR, OPTCR; } FLASH_t;
typedef struct { REG CR, PLLCFGR, CFGR, CIR, AHB1RSTR, AHB2RSTR, AHB3RSTR, r0,
                 APB1RSTR, APB2RSTR, r1[2], AHB1ENR, AHB2ENR, AHB3ENR, r2,
                 APB1ENR, APB2ENR; } RCC_t;
typedef struct { REG MODER, OTYPER, OSPEEDR, PUPDR, IDR, ODR, BSRR, LCKR, AFR[2]; } GPIO_t;
typedef struct { REG SR, DR, BRR, CR1, CR2, CR3, GTPR; } USART_t;
typedef struct { REG CR1, CR2, SR, DR, CRCPR, RXCRCR, TXCRCR, I2SCFGR, I2SPR; } SPI_t;
typedef struct { REG CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER, CNT, PSC, ARR,
                 RCR, CCR[4], BDTR, DCR, DMAR, OR; } TIM_t;
typedef struct { REG CR, NDTR, PAR, M0AR, M1AR, FCR; } DMA_Stream_t;
typedef struct { REG LISR, HISR, LIFCR, HIFCR; DMA_Stream_t S[8]; } DMA_t;

/* Peripheral base addresses (RM0090 Table 1) */
#define TIM2    ((TIM_t   *)0x40000000u)
#define TIM5    ((TIM_t   *)0x40000C00u)
#define USART2  ((USART_t *)0x40004400u)
#define TIM1    ((TIM_t   *)0x40010000u)
#define SPI1    ((SPI_t   *)0x40013000u)
#define GPIOA   ((GPIO_t  *)0x40020000u)
#define GPIOC   ((GPIO_t  *)0x40020800u)
#define GPIOD   ((GPIO_t  *)0x40020C00u)
#define RCC     ((RCC_t   *)0x40023800u)
#define FLASH   ((FLASH_t *)0x40023C00u)
#define DMA2    ((DMA_t   *)0x40026400u)

/* Cortex-M4 core registers (ARMv7-M Architecture Reference Manual, B3) */
typedef struct { REG CTRL, LOAD, VAL, CALIB; } SysTick_t;
#define SYSTICK   ((SysTick_t *)0xE000E010u)
#define NVIC_ISER ((REG *)0xE000E100u)            /* set-enable, one bit per IRQ */
#define NVIC_IPR  ((volatile uint8_t *)0xE000E400u) /* one priority byte per IRQ  */
#define PWR_CR    (*(REG *)0x40007000u)           /* VOS: regulator scale, bits 15:14 */
#define SCB_SHPR3 (*(REG *)0xE000ED20u)           /* SysTick priority, bits 31:24 */
#define SCB_CPACR (*(REG *)0xE000ED88u)           /* coprocessor (FPU) access     */
#define DEMCR     (*(REG *)0xE000EDFCu)           /* debug: bit 24 enables DWT    */
#define DWT_CTRL  (*(REG *)0xE0001000u)
#define DWT_CYCCNT (*(REG *)0xE0001004u)          /* counts CPU clock cycles      */

/* Bits used (RM0090 chapters 6, 8, 10, 17, 18, 28, 30) */
#define RCC_CR_HSEON      (1u << 16)
#define RCC_CR_HSERDY     (1u << 17)
#define RCC_CR_HSEBYP     (1u << 18)
#define RCC_CR_PLLON      (1u << 24)
#define RCC_CR_PLLRDY     (1u << 25)
#define RCC_PLLCFGR_SRC_HSE (1u << 22)
#define RCC_AHB1ENR_GPIOA (1u << 0)
#define RCC_AHB1ENR_GPIOC (1u << 2)
#define RCC_AHB1ENR_GPIOD (1u << 3)
#define RCC_AHB1ENR_DMA2  (1u << 22)
#define RCC_APB1ENR_TIM2  (1u << 0)
#define RCC_APB1ENR_TIM5  (1u << 3)
#define RCC_APB1ENR_USART2 (1u << 17)
#define RCC_APB1ENR_PWR   (1u << 28)
#define RCC_APB2ENR_TIM1  (1u << 0)
#define RCC_APB2ENR_SPI1  (1u << 12)

#define USART_SR_TXE      (1u << 7)
#define USART_CR1_UE      (1u << 13)
#define USART_CR1_TXEIE   (1u << 7)
#define USART_CR1_TE      (1u << 3)

#define SPI_CR1_CPHA      (1u << 0)
#define SPI_CR1_CPOL      (1u << 1)
#define SPI_CR1_MSTR      (1u << 2)
#define SPI_CR1_BR_DIV8   (2u << 3)
#define SPI_CR1_SPE       (1u << 6)
#define SPI_CR1_SSI       (1u << 8)
#define SPI_CR1_SSM       (1u << 9)
#define SPI_CR2_RXDMAEN   (1u << 0)
#define SPI_CR2_TXDMAEN   (1u << 1)
#define SPI_SR_RXNE       (1u << 0)
#define SPI_SR_TXE        (1u << 1)
#define SPI_SR_BSY        (1u << 7)

#define TIM_CR1_CEN       (1u << 0)
#define TIM_DIER_UIE      (1u << 0)
#define TIM_SR_UIF        (1u << 0)
#define TIM_EGR_UG        (1u << 0)
#define TIM_CR1_ARPE      (1u << 7)
#define TIM_DIER_UDE      (1u << 8)
#define TIM_OC_PWM1_PRE   ((6u << 4) | (1u << 3))  /* one channel: PWM mode 1, preload */
#define TIM_CCER_ALL4     0x1111u                  /* CC1E..CC4E: four outputs on     */
#define TIM_BDTR_MOE      (1u << 15)               /* advanced timers: main output on */

#define DMA_CR_EN         (1u << 0)
#define DMA_CR_TCIE       (1u << 4)
#define DMA_CR_DIR_M2P    (1u << 6)
#define DMA_CR_MINC       (1u << 10)
#define DMA_CR_PSIZE16    (1u << 11)
#define DMA_CR_MSIZE16    (1u << 13)
#define DMA_CR_CHSEL(n)   ((uint32_t)(n) << 25)
#define DMA_LISR_TCIF0    (1u << 5)
#define DMA_LISR_TCIF3    (1u << 27)
#define DMA_LIFCR_S0_ALL  (0x3Du << 0)          /* clear every flag of stream 0 */
#define DMA_LIFCR_S3_ALL  (0x3Du << 22)         /* clear every flag of stream 3 */
#define DMA_HIFCR_S5_ALL  (0x3Du << 6)          /* clear every flag of stream 5 */

/* Interrupt numbers (RM0090 Table 61) */
#define IRQ_TIM2          28
#define IRQ_USART2        38
#define IRQ_DMA2_STREAM0  56

#endif
