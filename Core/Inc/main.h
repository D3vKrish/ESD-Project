/**
 * @file    main.h
 * @brief   Master header for the STM32F446RE Closed-Loop Current Controller.
 *
 * Design Philosophy:
 *   This project intentionally bypasses STM32CubeHAL drivers in favor of direct,
 *   bare-metal CMSIS register manipulation for deterministic timing, minimal flash/RAM
 *   footprint, and full visibility into hardware behavior.
 *
 *   Because no HAL_Init() or SystemClock_Config() is invoked at boot, the MCU runs
 *   on its power-on default 16 MHz HSI (High-Speed Internal RC oscillator) across
 *   SYSCLK, HCLK (AHB), PCLK1 (APB1), and PCLK2 (APB2). Every prescaler, baud rate,
 *   and timer period in this project is derived directly from 16,000,000 Hz.
 */

/* Include modular peripheral drivers so main.c gets all hardware interfaces */
#include "i2c.h"    /* Bare-metal I2C1 driver and INA219 current sensor APIs */
#include "spi.h"    /* Bare-metal SPI1 master driver and 16-byte telemetry frame */
#include <stdio.h>  /* Needed for snprintf() formatted UART debug telemetry strings */
#include <string.h> /* Standard string/memory helpers (e.g., memcpy/memset if needed) */

/* ============================================================================
 * RCC (Reset and Clock Control) Peripheral Clock Enable Bit Masks
 * ============================================================================
 * Every STM32 peripheral starts gated off (clock disabled) after reset to save
 * power. Reading/writing a peripheral's registers before enabling its RCC bit
 * has no effect.
 *
 * Naming Convention:
 *   Macros end with a 'B' suffix (e.g., RCC_AHB1ENR_GPIOAENB) or use peripheral
 *   instance prefixes so they never collide with CMSIS stm32f446xx.h definitions,
 *   while keeping the exact hardware bit positions explicitly documented here.
 *   All shifts use '1U' (unsigned) to avoid signed integer overflow / UB in C.
 */

/* AHB1 Bus Clock Enables (RCC->AHB1ENR) - GPIO Ports A, B, and C */
#define RCC_AHB1ENR_GPIOAENB     (1U << 0)  /* Bit 0: Enable clock for Port A (USART2 PA2, SPI1 PA4-PA7) */
#define RCC_AHB1ENR_GPIOBENB     (1U << 1)  /* Bit 1: Enable clock for Port B (TIM3 PWM PB4, I2C1 PB6/PB7) */
#define RCC_AHB1ENR_GPIOCENB     (1U << 2)  /* Bit 2: Enable clock for Port C (Nucleo User Button B1 on PC13) */

/* APB1 Bus Clock Enables (RCC->APB1ENR) - Low/Medium-speed peripherals */
#define RCC_APB1ENR_TIM2ENB      (1U << 0)  /* Bit 0: Enable clock for TIM2 (32-bit 1 MHz system microsecond timer) */
#define RCC_APB1ENR_TIM3ENB      (1U << 1)  /* Bit 1: Enable clock for TIM3 (16-bit 10 kHz PWM generator on CH1) */
#define RCC_APB1ENR_USART2ENB    (1U << 17) /* Bit 17: Enable clock for USART2 (ST-LINK Virtual COM debug UART) */

/* ============================================================================
 * General-Purpose Timer (TIM2 & TIM3) Register Bit Masks
 * ============================================================================ */
#define TIM_CR1_CENB         (1U << 0)  /* TIMx_CR1 Bit 0: Counter Enable (1 = timer starts counting) */
#define TIM_CR1_ARPEB        (1U << 7)  /* TIMx_CR1 Bit 7: Auto-Reload Preload Enable (buffers ARR updates until next update event to prevent glitches) */
#define TIM_EGR_UGB          (1U << 0)  /* TIMx_EGR Bit 0: Update Generation (immediately loads PSC/ARR shadow registers from preload without waiting for overflow) */
#define TIM_CCMR1_OC1PEB     (1U << 3)  /* TIMx_CCMR1 Bit 3: Output Compare 1 Preload Enable (buffers CCR1 duty-cycle writes until update event, ensuring glitch-free PWM) */
#define TIM_CCMR1_OC1M_PWM1B (3U << 5)  /* TIMx_CCMR1 Bits [6:4] = 110b (0x6 << 4 = 3 << 5): PWM Mode 1 (output active HIGH while CNT < CCR1, LOW when CNT >= CCR1) */
#define TIM_CCER_CC1EB       (1U << 0)  /* TIMx_CCER Bit 0: Capture/Compare 1 Output Enable (routes CH1 signal to physical GPIO pin PB4) */

/* ============================================================================
 * USART2 Register Bit Masks (Debug Console over Nucleo ST-LINK VCP)
 * ============================================================================ */
#define USART_CR1_UEB        (1U << 13) /* USART_CR1 Bit 13: USART Enable (turns on baud generator and serial logic) */
#define USART_CR1_TEB        (1U << 3)  /* USART_CR1 Bit 3: Transmitter Enable (sends idle frame and enables TX shift register on PA2) */
#define USART_SR_TXEB        (1U << 7)  /* USART_SR Bit 7: Transmit Data Register Empty (1 = DR can accept next byte without overwriting previous byte) */


/* ============================================================================
 * Internal Helper Function Prototypes (File-Local to main.c)
 * ============================================================================
 * Marked 'static' because they are private to main.c's translation unit and
 * not intended for external linkage. Declaring them here keeps main.c tidy.
 */
static void timer_init(void);                                              /* Configures TIM2 as a 1 MHz free-running microsecond clock */
static void pwm_init(void);                                                /* Configures TIM3_CH1 on PB4 for 10 kHz hardware PWM */
static void pwm_set_duty(uint16_t duty);                                   /* Safely clamps and updates TIM3->CCR1 duty cycle [0..PWM_PERIOD] */
static void button_init(void);                                             /* Configures Nucleo blue user button (PC13) as pulled-up input */
__attribute__((unused)) static int button_is_pressed(void);                /* Debounced button reader retained for future manual trigger/override; suppressed unused warning */
static uint16_t pid_update(int32_t measured_ua, int32_t target_ua, float dt); /* Discrete PI controller with anti-windup clamping */
static void uart_init(void);                                               /* Configures USART2 on PA2 at 115200 baud, 8N1, TX-only */
static void uart_print(const char *s);                                     /* Blocking null-terminated string transmit over USART2 */

