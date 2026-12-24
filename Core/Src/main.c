/**
 * @file    main.c
 * @brief   Main firmware entry point: bare-metal timers, 10 kHz PWM, 50 Hz PI loop,
 *          and 10 Hz SPI telemetry streaming to ESP32.
 *
 * System Clock Context:
 *   No PLL / HAL_RCC_ClockConfig() is called, so SystemInit() leaves SYSCLK,
 *   AHB (HCLK), APB1 (PCLK1), and APB2 (PCLK2) all running directly from the
 *   internal 16 MHz HSI oscillator. FPU (CP10/CP11) is already enabled by
 *   SystemInit() in system_stm32f4xx.c, allowing single-cycle float math in pid_update().
 */

#include "main.h" /* Pulls in i2c.h, spi.h, stdio.h, string.h, register bit masks, and prototypes */

/* ============================================================================
 * TIM2: Free-Running 1 MHz (1 us/tick) 32-Bit System Timebase
 * ============================================================================
 * Why TIM2 instead of SysTick or HAL_GetTick()?
 *   1. TIM2 on STM32F446 is a true 32-bit up-counter (unlike 16-bit TIM3/TIM4),
 *      giving 2^32 microseconds (~71.58 minutes) before wraparound.
 *   2. 1 us resolution allows non-blocking cooperative scheduling (50 Hz PID,
 *      10 Hz SPI TX) AND directly provides the microsecond timestamp field in
 *      the SPI telemetry packet without any interrupt overhead.
 */
static void timer_init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM2ENB; /* Gate ON TIM2 clock (PCLK1 = 16 MHz) before touching TIM2 registers */
    TIM2->PSC = 16 - 1;                  /* Prescaler = 15 (hardware divides by PSC + 1): 16 MHz / 16 = 1.000 MHz (1 us/tick) */
    TIM2->ARR = 0xFFFFFFFF;              /* Auto-Reload = max 32-bit unsigned value so TIM2 counts freely through full range */
    TIM2->EGR = TIM_EGR_UGB;             /* Force immediate Update Event so PSC=15 is copied from preload into active prescaler NOW */
    TIM2->CR1 = TIM_CR1_CENB;            /* Enable counter (CEN=1); TIM2->CNT now increments by 1 every microsecond */
}

/* ============================================================================
 * TIM3_CH1 (PB4 / Nucleo D5): 10 kHz Hardware PWM for Load/Power Stage
 * ============================================================================
 * Why 10 kHz PWM?
 *   - 10 kHz is 200x faster than our 50 Hz (20 ms) PI control loop, so the RC/LC
 *     or MOSFET power stage sees a smooth averaged current within each PI step.
 *   - With a 16 MHz clock, ARR = 1599 gives exactly 10.000 kHz while still
 *     preserving 1600 discrete duty-cycle steps (~10.64-bit resolution, ~0.0625%/step).
 */
static void pwm_init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBENB; /* Gate ON GPIOB clock for PB4 */
    RCC->APB1ENR |= RCC_APB1ENR_TIM3ENB;  /* Gate ON TIM3 clock (PCLK1 = 16 MHz) */

    /* Configure PB4 (Nucleo D5) -> Alternate Function AF2 (TIM3_CH1) */
    GPIOB->MODER &= ~(3u << 8);           /* Clear PB4 2-bit mode field (bits [9:8] = 4 * 2) first so stale bits don't corrupt */
    GPIOB->MODER |= (2u << 8);            /* Set PB4 mode = 10b (Alternate Function mode) */
    GPIOB->AFR[0] &= ~(0xFu << 16);       /* Clear PB4 4-bit AF field in AFRL (AFR[0], bits [19:16] = 4 * 4) */
    GPIOB->AFR[0]  |= (2u << 16);         /* Select AF2 on PB4 (STM32F446 datasheet: PB4 AF2 = TIM3_CH1) */
    GPIOB->OSPEEDR |= (3u << 8);          /* Set PB4 slew rate = 11b (Very High Speed) for crisp 10 kHz PWM edges */

    /* Configure TIM3 timebase and Channel 1 output compare */
    TIM3->PSC  = 0;                       /* Prescaler = 0 (divide by 1): timer ticks at full 16 MHz */
    TIM3->ARR  = PWM_PERIOD;              /* 1599 -> period = (1599 + 1) / 16 MHz = 100 us -> 10.000 kHz PWM frequency */
    TIM3->CCR1 = 0;                       /* Start at 0% duty cycle (safe power-up state: load OFF until PI ramps up) */
    TIM3->CCMR1 |= TIM_CCMR1_OC1M_PWM1B | TIM_CCMR1_OC1PEB; /* PWM Mode 1 (HIGH when CNT < CCR1) + CCR1 preload buffer enabled */
    TIM3->CCER  |= TIM_CCER_CC1EB;        /* Enable CH1 output driver onto physical pin PB4 (active high polarity) */
    TIM3->CR1   |= TIM_CR1_ARPEB | TIM_CR1_CENB; /* Enable ARR preload buffering and start TIM3 counter */
}

/* Helper to safely clamp and write PWM duty cycle [0 .. PWM_PERIOD] */
static void pwm_set_duty(uint16_t duty) {
    if (duty > PWM_PERIOD) duty = PWM_PERIOD; /* Guard against out-of-range duty (> 100%) causing erratic compare match */
    TIM3->CCR1 = duty;                        /* Buffered via OC1PEB: takes effect cleanly at next PWM cycle boundary */
}

/* ============================================================================
 * Nucleo-F446RE Blue User Button B1 (PC13)
 * ============================================================================
 * Note: On the Nucleo-64 board, B1 pulls PC13 LOW to GND when pressed.
 *       Kept initialized and debounced for future manual override / setpoint toggle
 *       without triggering unused-function warnings.
 */
static void button_init(void) {
    /* Set PC13 to digital input with internal weak pull-up (~40 kOhm) */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCENB; /* Gate ON GPIOC clock */
    GPIOC->MODER &= ~(3u << 26);          /* Clear PC13 mode bits [27:26] (= 13 * 2) -> 00b (Input mode) */
    GPIOC->PUPDR  = (GPIOC->PUPDR & ~(3u << 26)) | (1u << 26); /* Set PC13 pull bits [27:26] = 01b (Pull-Up so idle reads 1) */
}

/* Software-debounced button reader (requires 2 consecutive identical samples to switch state) */
__attribute__((unused)) static int button_is_pressed(void) {
    static uint8_t count = 0;             /* Consecutive mismatch counter across polling calls */
    static uint8_t state = 0;             /* Debounced output state (0 = released, 1 = pressed) */
    uint8_t raw = !(GPIOC->IDR & (1u << 13)); /* Invert PC13 bit 13 because B1 is active-LOW when pressed */
    if (raw != state) {
        /* Wait for 2 consistent consecutive reads before accepting transition (rejects switch contact bounce) */
        if (++count >= 2) {
            state = raw;
            count = 0;
        }
    } else {
        count = 0;                        /* Reset debounce counter whenever input matches current stable state */
    }
    return state;
}

/* ============================================================================
 * Discrete Closed-Loop PI Current Controller (Target = 25 mA / 25,000 uA)
 * ============================================================================
 * Why PI only (Kd = 0)?
 *   Earlier tuning with Kp = 0.05 and Kd = 0.002 caused severe bang-bang hunting
 *   between 0 mA and 75 mA because:
 *     1) Resistive load + fast PWM current steps amplify derivative noise (Kd kick).
 *     2) Error is measured in microamperes (~25,000 uA initial step), so even
 *        small gains immediately saturated CCR1 against [0, 1599].
 *   Tuning down to Kp = 0.006 and Ki = 0.03 with Kd = 0 eliminates derivative
 *   chatter while the integral term drives steady-state offset smoothly to 0 uA.
 */
static float Kp = 0.006f;                 /* Proportional gain: ~150 PWM counts for full 25,000 uA initial error (~9.4% immediate step) */
static float Ki = 0.03f;                  /* Integral gain: accumulates error*dt to hold exact steady-state duty once error -> 0 */
static float pid_integral = 0.0f;         /* Persistent integrated current error state (units: uA * s) */

static uint16_t pid_update(int32_t measured_ua, int32_t target_ua, float dt) {
    float error = (float)(target_ua - measured_ua); /* Positive error => measured current too low => increase PWM duty */

    /* Proportional term: instantaneous response proportional to present error */
    float P = Kp * error;

    /* Integral term with strict back-calculation-style anti-windup clamping:
     * Clamps pid_integral so Ki * pid_integral never exceeds [0, PWM_PERIOD].
     * Why? Without clamping, if load is disconnected (measured=0), integral would
     * grow huge and cause massive current overshoot once load is reconnected. */
    pid_integral += error * dt;
    float max_integral = (float)PWM_PERIOD / Ki; /* Exact integral state corresponding to 100% PWM output (1599 / 0.03 = 53300) */
    if (pid_integral > max_integral) pid_integral = max_integral;
    else if (pid_integral < 0.0f)    pid_integral = 0.0f; /* Floor at 0 because PWM duty cannot be negative */
    float I = Ki * pid_integral;

    /* Combine P + I and saturate final actuator command to valid hardware CCR1 range [0, 1599] */
    float output = P + I;
    if (output < 0.0f) output = 0.0f;
    if (output > (float)PWM_PERIOD) output = (float)PWM_PERIOD;

    return (uint16_t)output;              /* Truncate float to 16-bit timer compare register value */
}

/* ============================================================================
 * USART2 (PA2 TX -> ST-LINK Virtual COM Port) at 115200 baud, 8N1
 * ============================================================================
 * Why USART2 on PA2?
 *   On the ST Nucleo-F446RE board, PA2 (USART2_TX) is hard-wired on-board to the
 *   ST-LINK/V2-1 MCU, exposing serial debug logs directly over the USB programming
 *   cable with zero extra USB-UART adapters required.
 */
static void uart_init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAENB;  /* Gate ON GPIOA clock for PA2 */
    RCC->APB1ENR |= RCC_APB1ENR_USART2ENB; /* Gate ON USART2 clock (PCLK1 = 16 MHz) */

    GPIOA->MODER &= ~(3u << 4);            /* Clear PA2 mode bits [5:4] (= 2 * 2) */
    GPIOA->MODER  |= (2u << 4);            /* Set PA2 mode = 10b (Alternate Function) */
    GPIOA->AFR[0] &= ~(0xFu << 8);         /* Clear PA2 AF bits [11:8] (= 2 * 4) in AFRL */
    GPIOA->AFR[0] |= (7u << 8);            /* Select AF7 on PA2 (STM32F446 datasheet: PA2 AF7 = USART2_TX) */
    USART2->BRR = 16000000 / 115200;       /* Integer baud divisor = 138 (actual 115,942 bps = +0.64% error, well within +/-2% UART tolerance) */
    USART2->CR1 = USART_CR1_UEB | USART_CR1_TEB; /* Enable USART peripheral (UE=1) and Transmitter (TE=1); 8N1 is reset default */
}

/* Blocking polled string print (safe for startup messages and 10 Hz debug logs) */
static void uart_print(const char *s) {
    while (*s) {
        while (!(USART2->SR & USART_SR_TXEB)); /* Spin until TX data register empty (prevents overwriting byte still moving to shift reg) */
        USART2->DR = *s++;                     /* Write next ASCII character and advance pointer */
    }
}



int main(void) {
    char msg[120];                        /* Stack buffer for formatted diagnostic strings sent over USART2 */

    /* --- 1. Bring up UART first so every subsequent init step can report status --- */
    uart_init();
    uart_print("UART ready\r\n");

    /* --- 2. Start 1 MHz TIM2 timestamp clock & SPI1 Master link to ESP32 --- */
    timer_init();
    spi_init();
    uart_print("SPI1 Master ready\r\n");

    /* --- 3. Initialize I2C1 bus and probe/configure INA219 current sensor --- */
    I2C1_Init();
    int i2c_status = INA219_Init();
    if (i2c_status == 0) {
        uart_print("INA219 ready\r\n");
    } else {
        /* Report negative failure code (-1..-6) identifying exact I2C stage that timed out or NACKed */
        snprintf(msg, sizeof msg, "INA219 INIT FAILED (error %d)\r\n", i2c_status);
        uart_print(msg);
    }

    /* --- 4. Initialize 10 kHz PWM output (at 0% duty) and user button --- */
    pwm_init();
    button_init();
    uart_print("PWM and Button ready\r\n");

    /* --- 5. Cooperative Non-Blocking Real-Time Superloop State --- */
    uint32_t next_pid = 0, next_tx = 0;   /* Next scheduled microsecond deadlines (0 => run immediately on first pass) */
    uint16_t seq = 0;                     /* Monotonic 16-bit telemetry packet counter (0..65535 wrap) */
    int32_t latest_current_ua = 0;        /* Most recent INA219 current sample shared between 50 Hz PID and 10 Hz SPI TX */
    uint16_t current_pwm = 0;             /* Most recent computed TIM3->CCR1 duty value for UART diagnostics */
    int i2c_read_err = 0;                 /* Tracks whether latest INA219 read succeeded (0) or returned an I2C error (< 0) */

    for (;;) {
        uint32_t now = TIM2->CNT;         /* Snapshot current 1 MHz hardware microsecond timestamp */

        /* --------------------------------------------------------------------
         * Task A: 50 Hz Closed-Loop PI Current Control (Every 20,000 us = 20 ms)
         * --------------------------------------------------------------------
         * Signed subtraction `(int32_t)(now - next_pid) >= 0` is wraparound-safe
         * across the 32-bit TIM2->CNT rollover (~71.58 min) as long as task periods
         * are under 2^31 us (~35.8 min).
         */
        if ((int32_t)(now - next_pid) >= 0) {
            next_pid = now + PID_INTERVAL_US; /* Schedule next 20 ms tick relative to execution instant (prevents catch-up burst) */
            i2c_read_err = INA219_ReadCurrent_uA(&latest_current_ua); /* Sample shunt voltage at 100 uA resolution */

            /* Run PI update with fixed dt = 0.02 s (20 ms) and apply new duty cycle to TIM3_CH1 */
            current_pwm = pid_update(latest_current_ua, TARGET_CURRENT_UA, 0.02f);
            pwm_set_duty(current_pwm);
        }

        /* --------------------------------------------------------------------
         * Task B: 10 Hz Telemetry Transmission to ESP32 (Every 100,000 us = 100 ms)
         * --------------------------------------------------------------------
         * Sends 16-byte DMA-aligned frame over SPI1 and mirrors human-readable status
         * to ST-LINK UART for bench verification against ESP32 Serial output.
         */
        if ((int32_t)(now - next_tx) >= 0) {
            next_tx = now + 100000;       /* Schedule next 100 ms telemetry packet */
            payload_spi t = {
                .sync      = SYNC_DATA,   /* 0xA55A magic header expected by ESP32 RX parser */
                .seq        = seq++,      /* Stamp packet sequence number and post-increment for next frame */
                .timestamp  = now,        /* STM32 microsecond timestamp so ESP32/dashboard can verify sample pacing */
                .current_ua = latest_current_ua, /* Latest measured current in microamperes */
                .checksum   = 0,          /* Zeroed before checksum calc (though calc_checksum only sums bytes 0..11) */
                .reserved   = 0           /* Explicit 2-byte zero padding to make struct 16 bytes for ESP32 32-bit DMA */
            };
            /* Compute 16-bit additive sum over the first 12 bytes (sync + seq + timestamp + current_ua) */
            t.checksum = calc_checksum((const uint8_t *)&t, 12);

            /* Clock out all 16 bytes to ESP32 SPI slave under manual PA4 CS control */
            spi_send_telemetry(&t);

            /* Mirror diagnostic line over USART2 so STM32 & ESP32 readings can be cross-checked side-by-side */
            if (i2c_read_err != 0) {
                snprintf(msg, sizeof msg, "[SPI TX] seq=%u time=%lu us I_meas=0 uA [I2C ERR %d] PWM=%u\r\n",
                         t.seq, (unsigned long)t.timestamp, i2c_read_err, current_pwm);
            } else {
                /* Integer fixed-point formatting (mA.tenths) avoids enabling float printf (%f) in newlib-nano */
                int32_t ma_whole = t.current_ua / 1000;
                int32_t ma_frac = (t.current_ua % 1000) / 100;
                if (ma_frac < 0) ma_frac = -ma_frac; /* Ensure fractional digit never prints negative sign on negative current */
                snprintf(msg, sizeof msg, "[SPI TX] seq=%u time=%lu us I_meas=%ld uA (%ld.%ld mA, target=%ld uA) PWM=%u\r\n",
                         t.seq, (unsigned long)t.timestamp, (long)t.current_ua, (long)ma_whole, (long)ma_frac,
                         (long)TARGET_CURRENT_UA, current_pwm);
            }
            uart_print(msg);
        }
    }
}
