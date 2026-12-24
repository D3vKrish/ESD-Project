/**
 * @file    spi.h
 * @brief   Bare-metal SPI1 Master driver, control constants, and 16-byte DMA telemetry protocol.
 *
 * Architectural Decision (Why SPI Replaced CAN):
 *   Originally, telemetry used bxCAN with an SN65HVD230 transceiver, which suffered
 *   from bus-off / TEC=128 stalls when no active CAN ACK node was present or when the
 *   transceiver entered standby. Replacing CAN with direct 3.3V SPI1 (Master on STM32,
 *   DMA Slave on ESP32) removes external transceivers, needs zero bus-ACK negotiation,
 *   and allows deterministic burst transfers at 500 kHz.
 *
 * Wiring (STM32F446RE -> ESP32 VSPI Slave, Direct 3.3V):
 *   - PA4 (Nucleo A2)  -> ESP32 GPIO 5  (CS / NSS, manual GPIO active-LOW)
 *   - PA5 (Nucleo D13) -> ESP32 GPIO 18 (SCK, 500 kHz)
 *   - PA6 (Nucleo D12) -> ESP32 GPIO 19 (MISO, unused by telemetry TX, clocked full-duplex)
 *   - PA7 (Nucleo D11) -> ESP32 GPIO 23 (MOSI, STM32 -> ESP32 frame bytes)
 *   - GND              -> GND           (Common signal return)
 */

#include "stm32f4xx.h" /* CMSIS device definitions for SPI1, GPIOA, RCC, and stdint/stddef types */

/* ============================================================================
 * RCC Peripheral Clock Enable Bit Masks for SPI1
 * ============================================================================ */
#define RCC_APB2ENR_SPI1ENB      (1U << 12) /* Bit 12 of RCC->APB2ENR: Enable clock for SPI1 (APB2 runs at 16 MHz HSI) */
#define RCC_AHB1ENR_GPIOAENB     (1U << 0)  /* Bit 0 of RCC->AHB1ENR: Enable clock for Port A (PA4-PA7 pins) */

/* ============================================================================
 * SPI1 Control & Status Register Bit Masks
 * ============================================================================ */
#define SPI1_CR1_CPHA        (1U << 0)  /* CR1 Bit 0: Clock Phase (0 = sample data on 1st/leading clock edge -> SPI Mode 0 with CPOL=0) */
#define SPI1_CR1_CPOL        (1U << 1)  /* CR1 Bit 1: Clock Polarity (0 = SCK idles LOW -> matches ESP32 spi_slave mode=0) */
#define SPI1_CR1_MSTR        (1U << 2)  /* CR1 Bit 2: Master Selection (1 = STM32 generates SCK and initiates all transfers) */
#define SPI1_CR1_SPE         (1U << 6)  /* CR1 Bit 6: SPI Enable (must be set AFTER configuring CR1 parameters) */
#define SPI1_CR1_LSBFIRST    (1U << 7)  /* CR1 Bit 7: Frame Format (0 = MSB transmitted first, standard big/little byte stream ordering) */
#define SPI1_CR1_SSI         (1U << 8)  /* CR1 Bit 8: Internal Slave Select (forced HIGH when SSM=1 to prevent hardware Master Mode Fault MODF) */
#define SPI1_CR1_SSM         (1U << 9)  /* CR1 Bit 9: Software Slave Management (disconnects internal NSS sense so PA4 can be driven manually as GPIO CS) */
#define SPI1_CR1_BR_DIV32    (4U << 3)  /* CR1 Bits [5:3] = 100b (4 << 3): Baud Rate = fPCLK2 / 32 = 16 MHz / 32 = 500 kHz for clean jumper-wire edges */
#define SPI1_SR_RXNE         (1U << 0)  /* SR Bit 0: Receive Buffer Not Empty (1 = full-duplex RX byte has arrived; must be read to clear RXNE/avoid OVR) */
#define SPI1_SR_TXE          (1U << 1)  /* SR Bit 1: Transmit Buffer Empty (1 = DR is ready for the next outgoing byte) */
#define SPI1_SR_BSY          (1U << 7)  /* SR Bit 7: Busy Flag (1 = SPI is still shifting bits on SCK/MOSI; wait for 0 BEFORE raising CS!) */

/* ============================================================================
 * Control Loop & Telemetry Protocol Constants
 * ============================================================================ */
#define TARGET_CURRENT_UA   25000 /* Closed-loop PI setpoint: 25,000 uA = 25.0 mA steady-state target current */
#define PWM_PERIOD          1599  /* TIM3 Auto-Reload value: f_PWM = 16 MHz / (1599 + 1) = 10.000 kHz with 1600 discrete duty steps */
#define PID_INTERVAL_US     20000 /* PI control loop period: 20,000 us = 20 ms -> 50 Hz sample/update frequency */
#define SYNC_DATA           0xA55A /* 16-bit frame magic header (alternating 10100101_01011010 bit pattern) to reject floating/idle 0x0000 or 0xFFFF lines */

/* ============================================================================
 * 16-Byte Aligned SPI Telemetry Frame Definition
 * ============================================================================
 * CRITICAL DESIGN DETAIL (Why 16 Bytes Instead of 14):
 *   On the receiving ESP32, the ESP-IDF `spi_slave` driver uses DMA whose RX
 *   buffer length and transfer size must be multiples of 4 bytes (32-bit word aligned).
 *   An earlier 14-byte struct caused the ESP32 DMA engine to truncate the final 2 bytes
 *   and slip frame alignment, producing "Bad magic" and "Checksum mismatch" errors.
 *   Adding `uint16_t reserved` pads `sizeof(payload_spi)` to exactly 16 bytes (4 x 32-bit words).
 *
 * __attribute__((packed)) prevents the ARM GCC compiler from inserting hidden struct
 * alignment padding bytes between fields, guaranteeing identical byte offsets on
 * both the Cortex-M4 STM32 and Xtensa LX6 ESP32 (both little-endian MCUs):
 *   Offset  0..1  (2B): sync       = 0xA55A (wire bytes: 0x5A, 0xA5 in little-endian)
 *   Offset  2..3  (2B): seq        = Monotonic packet counter for packet-loss detection
 *   Offset  4..7  (4B): timestamp  = STM32 TIM2 microsecond timestamp (1 us/tick)
 *   Offset  8..11 (4B): current_ua = Signed measured load current in microamperes (uA)
 *   Offset 12..13 (2B): checksum   = 16-bit unsigned byte sum over offsets [0..11]
 *   Offset 14..15 (2B): reserved   = 0x0000 (4-byte DMA tail padding; excluded from checksum)
 */
typedef struct __attribute__((packed)) {
    uint16_t sync;
    uint16_t seq;
    uint32_t timestamp;
    int32_t  current_ua;
    uint16_t checksum;
    uint16_t reserved;
} payload_spi;


/* ============================================================================
 * Public SPI1 Telemetry Functions
 * ============================================================================ */
void spi_init(void);                                    /* Configures PA4-PA7 and enables SPI1 in Master Mode 0 at 500 kHz */
uint8_t spi_transfer(uint8_t tx);                       /* Sends and receives a single full-duplex byte over SPI1 */
uint16_t calc_checksum(const uint8_t *data, size_t len);/* Computes 16-bit additive byte checksum over `len` bytes */
void spi_send_telemetry(const payload_spi *t);          /* Wraps 16-byte struct transmission in CS assertion + DMA setup/hold delays */



