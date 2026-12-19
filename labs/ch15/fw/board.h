/* board.h: what differs between the boards the bench firmware supports.
 * Choose with `make BOARD=disco` (default), `make BOARD=nucleo_f446` or
 * `make BOARD=blackpill_f411`. Only the disco build is run in this chapter
 * (Renode simulates an STM32F407 Discovery); the other two compile, and the
 * values below follow ST's reference manuals, but test them on your board
 * (Lab 15.1, part 2) before trusting them. */
#ifndef BOARD_H
#define BOARD_H

#if defined(BOARD_NUCLEO_F446)
/* NUCLEO-F446RE: 8 MHz from the ST-LINK chip's MCO (HSE bypass), 168 MHz */
#define BOARD_NAME   "NUCLEO-F446RE"
#define HSE_BYPASS   1
#define PLL_M 8
#define PLL_N 336
#define PLL_P 2
#define PLL_Q 7
#define F_HCLK      168000000u
#define APB1_DIV 4
#define APB2_DIV 2
#define FLASH_WS 5
#define LED_PORT GPIOA          /* LD2 shares PA5 with SPI1 SCK: it flickers */
#define LED_PIN  5
#define LED_ON_LOW 0

#elif defined(BOARD_BLACKPILL_F411)
/* WeAct "Black Pill" STM32F411CEU6: 25 MHz crystal, 96 MHz (USB-friendly) */
#define BOARD_NAME   "Black Pill F411"
#define HSE_BYPASS   0
#define PLL_M 25
#define PLL_N 192
#define PLL_P 2
#define PLL_Q 4
#define F_HCLK       96000000u
#define APB1_DIV 2              /* APB1 may not exceed 50 MHz */
#define APB2_DIV 1
#define FLASH_WS 3
#define VOS_SCALE1 1            /* F411 resets in scale 2 (84 MHz max): raise it */
#define LED_PORT GPIOC          /* blue LED on PC13, lit when the pin is low */
#define LED_PIN  13
#define LED_ON_LOW 1

#else
/* STM32F4DISCOVERY (STM32F407VG): 8 MHz crystal, 168 MHz. Renode's board. */
#define BOARD_NAME   "STM32F4DISCOVERY"
#define HSE_BYPASS   0
#define PLL_M 8
#define PLL_N 336
#define PLL_P 2
#define PLL_Q 7
#define F_HCLK      168000000u
#define APB1_DIV 4
#define APB2_DIV 2
#define FLASH_WS 5
#define LED_PORT GPIOD          /* green LED LD4 on PD12 */
#define LED_PIN  12
#define LED_ON_LOW 0
#endif

#ifndef VOS_SCALE1
#define VOS_SCALE1 0            /* F407 and F446 reset in scale 1 already */
#endif

#define F_PCLK1     (F_HCLK / APB1_DIV)
#define F_PCLK2     (F_HCLK / APB2_DIV)
/* A timer on a divided bus runs at twice the bus clock (RM0090 6.2) */
#define F_TIM_APB1  (APB1_DIV == 1 ? F_PCLK1 : 2u * F_PCLK1)
#define F_TIM_APB2  (APB2_DIV == 1 ? F_PCLK2 : 2u * F_PCLK2)
/* RCC_CFGR codes for the bus dividers: 1 -> 0, 2 -> 4, 4 -> 5, 8 -> 6 */
#define PPRE(d) ((d) == 1 ? 0u : (d) == 2 ? 4u : (d) == 4 ? 5u : 6u)
#endif
