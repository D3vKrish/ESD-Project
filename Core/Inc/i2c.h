/**
 * @file    i2c.h
 * @brief   Bare-metal I2C1 driver & Texas Instruments INA219 current sensor interface.
 *
 * Hardware Connection (STM32F446RE <-> INA219 Breakout):
 *   - PB6 -> INA219 SCL (I2C1 Clock, AF4, Open-Drain + pull-up)
 *   - PB7 -> INA219 SDA (I2C1 Data,  AF4, Open-Drain + pull-up)
 *   - 3V3 -> INA219 VCC (Logic & power rail; matches STM32 3.3V CMOS I/O)
 *   - GND -> INA219 GND (Common ground reference)
 *
 * Design Choice:
 *   Directly polls I2C1 status registers (SR1/SR2) with bounded timeouts instead
 *   of HAL_I2C_Mem_Read(). Why? HAL I2C state machines on STM32F4 are notoriously
 *   fragile under bus glitches, whereas explicit register-level sequencing gives
 *   full control over the RM0390 2-byte read POS/ACK timing and clean error codes.
 */

#include "stm32f4xx.h" /* CMSIS device header providing I2C1, GPIOB, RCC structs and stdint types */

/* ============================================================================
 * INA219 Device & Register Addresses
 * ============================================================================ */
#define INA219_I2C_ADDR 0x40   /* 7-bit I2C slave address when A0=GND and A1=GND (shifted << 1 on the wire to 0x80 write / 0x81 read) */
#define INA219_REG_CONFIG 0x00 /* Register 0x00 (16-bit R/W): Operating mode, PGA shunt gain, ADC resolution/averaging, bus voltage range */
#define INA219_REG_SHUNT 0x01  /* Register 0x01 (16-bit signed two's complement R): Measured voltage drop across shunt resistor (1 LSB = 10 uV) */

/* ============================================================================
 * RCC Peripheral Clock Enables for I2C1
 * ============================================================================ */
#define RCC_AHB1ENR_GPIOBENB	(1U << 1)   /* Bit 1 of RCC->AHB1ENR: Clock Port B (needed before configuring PB6/PB7) */
#define RCC_APB1ENR_I2C1ENB     (1U << 21)  /* Bit 21 of RCC->APB1ENR: Clock I2C1 peripheral (runs on PCLK1 = 16 MHz) */

/* ============================================================================
 * I2C1 Register Bit Masks (Self-Documenting Explicit Shifts)
 * ============================================================================
 * Prefixed with 'I2C1_' so they remain distinct from CMSIS 'I2C_' macros while
 * making exact bit positions immediately visible during register debugging.
 */

/* I2C_CR1 (Control Register 1) Bit Masks */
#define I2C1_CR1_PE 	(1U << 0)   /* Bit 0: Peripheral Enable (1 = I2C state machine active; 0 = resets internal I2C logic & clears flags) */
#define I2C1_CR1_START	(1U << 8)   /* Bit 8: Start Generation (in Master mode, issues START or Repeated START once bus is idle/ready) */
#define I2C1_CR1_STOP	(1U << 9)   /* Bit 9: Stop Generation (releases SCL/SDA to issue STOP condition after current byte transfer completes) */
#define I2C1_CR1_ACK	(1U << 10)  /* Bit 10: Acknowledge Enable (1 = return ACK after receiving a byte; 0 = return NACK to end slave transmission) */
#define I2C1_CR1_POS	(1U << 11)  /* Bit 11: Acknowledge/PEC Position (1 = ACK bit controls the *next* byte in shift reg; mandatory for STM32F4 2-byte reads) */
#define I2C1_CR1_SWRST	(1U << 15)  /* Bit 15: Software Reset (forces I2C1 internal logic into reset even if BUSY flag is stuck from a prior glitch) */

/* I2C_SR1 (Status Register 1) Bit Masks */
#define I2C1_SR1_SB		(1U << 0)   /* Bit 0: Start Bit (Master mode: set when START condition has been physically transmitted; cleared by reading SR1 then writing DR) */
#define I2C1_SR1_ADDR	(1U << 1)   /* Bit 1: Address Sent/Matched (set after 7-bit address ACKed by slave; cleared strictly by reading SR1 followed by SR2) */
#define I2C1_SR1_BTF	(1U << 2)   /* Bit 2: Byte Transfer Finished (set when both DR and shift register are full on RX or both empty on TX) */
#define I2C1_SR1_TXE	(1U << 7)   /* Bit 7: Data Register Empty (TX path ready for next byte while previous byte shifts out) */
#define I2C1_SR1_AF		(1U << 10)  /* Bit 10: Acknowledge Failure (set if slave NACKs address/data; must be cleared in software by writing 0) */

/* I2C_SR2 (Status Register 2) Bit Masks */
#define I2C1_SR2_MSL	(1U << 0)   /* Bit 0: Master/Slave indicator (1 = interface is currently in Master mode) */
#define I2C1_SR2_BUSY   (1U << 1)   /* Bit 1: Bus Busy (hardware senses SDA or SCL low; 1 = communication ongoing or bus stuck low) */
#define I2C1_SR2_TRA    (1U << 2)   /* Bit 2: Transmitter/Receiver indicator (1 = Data bytes transmitted, 0 = Data bytes received) */

/* Software polling loop iteration ceiling (~few ms at 16 MHz) so a disconnected sensor never locks up the MCU forever */
#define I2C_TIMEOUT  100000

/* ============================================================================
 * Public API & Shared Diagnostic State
 * ============================================================================ */
extern int16_t latest_raw_shunt;                  /* Most recent raw 16-bit shunt ADC register reading (exposed for debugger Live Expressions) */
void I2C1_Init(void);                             /* Configures PB6/PB7 open-drain AF4 and initializes I2C1 at 100 kHz Standard Mode */
int INA219_Init(void);                            /* Programs INA219 CONFIG register (0x399F); returns 0 on success or negative phase code on failure */
int INA219_ReadShunt(int16_t *value);             /* Performs I2C pointer write + 2-byte repeated-START read of shunt register (0x01) */
int INA219_ReadCurrent_mA(int16_t *current_ma);   /* Convenience wrapper returning current in whole milliamps (1 mA resolution) */
int INA219_ReadCurrent_uA(int32_t *current_ua);   /* High-resolution wrapper returning current in microamps (100 uA resolution; used by PI loop) */
