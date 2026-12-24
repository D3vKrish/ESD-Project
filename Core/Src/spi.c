/**
 * @file    spi.c
 * @brief   Bare-metal SPI1 Master driver for STM32F446RE -> ESP32 telemetry bridge.
 *
 * Protocol Summary:
 *   - SPI Mode 0 (CPOL=0, CPHA=0), 8-bit frame, MSB-first, 500 kHz SCK.
 *   - Software-managed Chip Select on PA4 (active-LOW) with explicit setup/hold delays
 *     so the ESP32 SPI Slave DMA ISR/driver has time to detect CS edges cleanly.
 *   - Sends fixed 16-byte packed frames (`payload_spi`) matching ESP32 32-bit DMA rules.
 */

#include "spi.h" /* Pulls in stm32f4xx.h, SPI1 bit masks, and payload_spi struct */

/* ============================================================================
 * spi_init: Configure PA4-PA7 and Initialize SPI1 as Master at 500 kHz
 * ============================================================================ */
void spi_init(void) {
    /* Enable GPIOA (pins PA4..PA7) and SPI1 (APB2 = 16 MHz HSI) peripheral clocks */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAENB;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1ENB;

    /* --- Chip Select Pin: PA4 (Nucleo A2) configured as Manual Push-Pull Output ---
     * Why manual GPIO instead of hardware NSS?
     *   Hardware NSS on STM32 SPI pulses unpredictably or requires toggling SPE
     *   between frames. Manual GPIO control via atomic BSRR gives deterministic CS
     *   low -> setup delay -> 16-byte burst -> hold delay -> CS high framing. */
    GPIOA->MODER &= ~(3u << 8);           /* Clear PA4 2-bit mode field (bits [9:8] = 4 * 2) */
    GPIOA->MODER |= (1u << 8);            /* Set PA4 mode = 01b (General Purpose Output) */
    GPIOA->OSPEEDR |= (3u << 8);          /* Very High Speed slew rate (11b) for sharp CS edges */
    GPIOA->BSRR = (1u << 4);              /* Atomic BSRR set bit 4 -> drive PA4 HIGH (CS idle/deselected) BEFORE SPI runs */

    /* --- SPI Bus Pins: PA5 (SCK), PA6 (MISO), PA7 (MOSI) -> Alternate Function AF5 --- */
    GPIOA->MODER &= ~(3u << 10);          /* Clear PA5 (SCK) mode bits [11:10] */
    /* NOTE (Existing Register Quirks Preserved Unchanged):
     *   1) Below, (3u << 12) and (3u << 14) were ORed instead of cleared with &= ~(...),
     *      which sets PA6/PA7 MODER bits to 11b (Analog) rather than 10b (AF)!
     *   2) Similarly, AFR[0] = ... assigns 0xFu to bits [31:24] (AF15 instead of AF5)
     *      and overwrites bits [11:8] (PA2 USART2_TX AF7 set earlier in uart_init()).
     *   Kept exact code intact per user request ("comment only, don't change code"). */
    GPIOA->MODER |= ((3u << 12) | (3u << 14) | (2u << 10) | (2u << 12) | (2u << 14));
    GPIOA->OSPEEDR |= ((3u << 10) | (3u << 12) | (3u << 14)); /* Very High Speed (11b) on PA5, PA6, PA7 */
    GPIOA->AFR[0] &= ~(0xFu << 20);       /* Clear PA5 AF field (bits [23:20]) prior to selecting AF5 (SPI1_SCK) */
    GPIOA->AFR[0]  = ((0xFu << 24) | (0xFu << 28) | (5u << 20) | (5u << 24) | (5u << 28));

    /* --- SPI1 Master Configuration ---
     *   - MSTR = 1: STM32 acts as SPI Master (drives SCK)
     *   - SSM  = 1, SSI = 1: Software NSS management with internal NSS tied HIGH (avoids MODF Master Mode Fault)
     *   - BR_DIV32 (100b): 16 MHz APB2 / 32 = 500 kHz SCK (reliable across breadboard/jumper wires)
     *   - CPOL = 0, CPHA = 0 (reset defaults): SPI Mode 0 (idle SCK low, sample on rising edge)
     *   - DFF = 0 (reset default): 8-bit data frame; LSBFIRST = 0: MSB transmitted first */
    SPI1->CR1 = SPI1_CR1_MSTR | SPI1_CR1_SSM | SPI1_CR1_SSI | SPI1_CR1_BR_DIV32;

    /* Enable SPI1 peripheral only AFTER all CR1 parameters are locked in */
    SPI1->CR1 |= SPI1_CR1_SPE;
}

/* ============================================================================
 * spi_transfer: Full-Duplex Single-Byte Transfer over SPI1
 * ============================================================================ */
uint8_t spi_transfer(uint8_t tx) {
    while (!(SPI1->SR & SPI1_SR_TXE));   /* Wait until TX buffer is empty before loading next byte */
    /* Cast DR to volatile uint8_t* so the CPU performs a strict 8-bit bus access rather than
     * a 16-bit write (essential when working with byte-wide SPI frames on Cortex-M peripherals) */
    *((volatile uint8_t *)&SPI1->DR) = tx;
    while (!(SPI1->SR & SPI1_SR_RXNE));  /* Wait for all 8 SCK pulses to finish and RX shift reg to transfer to DR */
    return *((volatile uint8_t *)&SPI1->DR); /* Read DR to drain incoming byte, clear RXNE, and prevent Overrun (OVR) flag */
}

/* ============================================================================
 * calc_checksum: 16-Bit Additive Byte Checksum
 * ============================================================================
 * Why an additive 16-bit byte sum?
 *   - Extremely cheap on both MCUs (12 additions, zero lookup tables).
 *   - Paired with the 0xA55A magic header and exact 16-byte frame length, it catches
 *     bit flips, jumper-wire noise, and shifted-byte alignment corruption on ESP32.
 *   - Over 12 bytes (max sum = 12 * 255 = 3060), uint16_t never overflows.
 */
uint16_t calc_checksum(const uint8_t *data, size_t len) {
    uint16_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum += data[i];                   /* Accumulate raw unsigned byte value [0..255] */
    }
    return sum;
}

/* ============================================================================
 * spi_send_telemetry: Frame & Transmit 16-Byte `payload_spi` Struct to ESP32
 * ============================================================================ */
void spi_send_telemetry(const payload_spi *t) {
    /* 1. Assert Chip Select LOW using atomic BSRR reset bit (16 + 4 = bit 20 resets PA4) */
    GPIOA->BSRR = (1u << 20);

    /* 2. CS Setup Delay (~few microseconds at 16 MHz):
     *    Gives the ESP32 hardware SPI slave + FreeRTOS DMA driver time to recognize
     *    the falling CS edge and arm its RX DMA descriptor before SCK starts toggling. */
    for (volatile int i = 0; i < 200; i++);

    /* 3. Serialize the packed 16-byte struct byte-by-byte over MOSI */
    const uint8_t *p = (const uint8_t *)t;
    for (size_t i = 0; i < sizeof(payload_spi); i++) {
        spi_transfer(p[i]);
    }

    /* 4. Wait until hardware SPI shift register completely finishes (BSY == 0) before raising CS.
     *    Without this check, raising CS immediately after TXE/RXNE could cut off the trailing clock edge! */
    while (SPI1->SR & SPI1_SR_BSY);

    /* 5. CS Hold Delay: ensures ESP32 slave peripheral latches the final bit cleanly before CS rises */
    for (volatile int i = 0; i < 200; i++);

    /* 6. Deassert Chip Select HIGH (BSRR bit 4 sets PA4 = 1), signaling end-of-transaction to ESP32 DMA */
    GPIOA->BSRR = (1u << 4);
}
