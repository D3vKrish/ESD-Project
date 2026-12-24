/**
 * @file    i2c.c
 * @brief   Bare-metal STM32F446RE I2C1 Master driver and INA219 current sensor routines.
 *
 * Pin Mapping:
 *   - PB6 -> I2C1_SCL (Alternate Function AF4, Open-Drain + internal pull-up)
 *   - PB7 -> I2C1_SDA (Alternate Function AF4, Open-Drain + internal pull-up)
 *
 * Bus Parameters (derived from PCLK1 = 16 MHz HSI):
 *   - Mode: Standard Mode (100 kHz) for robust signal integrity on jumper wires.
 *   - Shunt Resistor: 0.1 Ohm (100 mOhm) on standard INA219 breakout boards (R100).
 */

#include "i2c.h" /* Pulls in stm32f4xx.h, INA219 register addresses, and I2C1 bit masks */

/* ============================================================================
 * I2C1_Init: Configure PB6/PB7 GPIO & Initialize I2C1 at 100 kHz Standard Mode
 * ============================================================================ */
void I2C1_Init(void){
	/* Enable peripheral clocks first; register writes are ignored while clock-gated */
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBENB; /* Clock GPIOB (PB6 & PB7) */
	RCC->APB1ENR |= RCC_APB1ENR_I2C1ENB;  /* Clock I2C1 peripheral (PCLK1 = 16 MHz) */

	/* Software-reset I2C1 peripheral before configuration:
	 * Clears stuck BUSY / state-machine lockups if the MCU was reset mid-transaction
	 * while an I2C slave was still holding SDA or expecting clocks. */
	I2C1->CR1 |= I2C1_CR1_SWRST;          /* Assert I2C1 internal reset (PE must be 0 or SWRST clears it) */
	for (volatile int i = 0; i < 2000; i++); /* Short volatile busy-wait so reset propagates through I2C logic */
	I2C1->CR1 &= ~I2C1_CR1_SWRST;         /* Release I2C1 from reset with all registers back to clean defaults */

	/* --- GPIO Configuration for PB6 (SCL) & PB7 (SDA) --- */
	/* 1. MODER: 2 bits per pin -> PB6 is bits [13:12], PB7 is bits [15:14]. Set to 10b (Alternate Function) */
	GPIOB->MODER &= ~((3u << 12) | (3u << 14));
	GPIOB->MODER |= ((2u << 12) | (2u << 14));

	/* 2. OTYPER: MUST be Open-Drain (1) for I2C! Push-pull would short VCC to GND if slave pulls SDA low (ACK/clock-stretch) */
	GPIOB->OTYPER |= (1u << 6) | (1u << 7);

	/* 3. PUPDR: Enable weak internal pull-ups (01b) as backup alongside breakout board's external pull-up resistors */
	GPIOB->PUPDR &= ~((3u << 12) | (3u << 14));
	GPIOB->PUPDR  |= ((1u << 12) | (1u << 14));

	/* 4. OSPEEDR: Set Very High Speed (11b) for crisp falling edges on open-drain bus */
	GPIOB->OSPEEDR |= (3u << 12) | (3u << 14);

	/* 5. AFRL (AFR[0]): 4 bits per pin -> PB6 is bits [27:24], PB7 is bits [31:28].
	 *    Set both to AF4 (I2C1_SCL / I2C1_SDA per STM32F446 datasheet AF table) */
	GPIOB->AFR[0] &= ~((0xFu << 24) | (0xFu << 28));
	GPIOB->AFR[0] |= ((4u << 24) | (4u << 28));

	/* --- I2C1 Timing & Enable Registers (RM0390 formulas for PCLK1 = 16 MHz) --- */
	I2C1->CR2   = 16;       /* FREQ[5:0] = 16 -> informs I2C timing generator that APB1 clock = 16 MHz (T_PCLK1 = 62.5 ns) */
	I2C1->CCR   = 80;       /* Standard Mode (F/S=0, 50% duty): T_high = T_low = CCR * T_PCLK1 = 80 * 62.5 ns = 5 us -> f_SCL = 100 kHz */
	I2C1->TRISE = 17;       /* Max Standard-Mode rise time = 1000 ns -> TRISE = (1000 ns / 62.5 ns) + 1 = 16 + 1 = 17 */
	I2C1->CR1   = I2C1_CR1_ACK | I2C1_CR1_PE; /* Enable peripheral (PE=1) and enable ACK generation on incoming bytes */
}


/* ============================================================================
 * INA219_Init: Reset Bus if Stuck & Program INA219 Configuration Register (0x00)
 * ============================================================================
 * Writes 16-bit config word 0x399F to INA219_REG_CONFIG (0x00):
 *   Bit 15     (RST=0)    : Normal operation (no reset)
 *   Bit 13     (BRNG=1)   : 32 V full-scale bus voltage range
 *   Bits 12:11 (PG=11b)   : Gain /8 -> +/-320 mV shunt ADC range (with 0.1 Ohm shunt -> +/-3.2 A max measurable current)
 *   Bits 10:7  (BADC=0011b): 12-bit bus ADC, 1 sample (532 us conversion)
 *   Bits 6:3   (SADC=0011b): 12-bit shunt ADC, 1 sample (532 us conversion; avoids multi-ms averaging lag in 50 Hz PID)
 *   Bits 2:0   (MODE=111b) : Shunt and bus voltage, continuous conversion
 *
 * Returns: 0 on success, negative error code (-1..-6) pinpointing exact failure stage.
 */
int INA219_Init(void){
	uint32_t reg_data;                    /* Loop countdown variable acting as bounded hardware timeout */

	/* 1. Wait for I2C bus idle (SR2.BUSY == 0). If stuck busy (e.g. residual noise), re-init I2C1 */
	reg_data = I2C_TIMEOUT;
	while ((I2C1->SR2 & I2C1_SR2_BUSY) && --reg_data);
	if (!reg_data) {
		I2C1_Init();                      /* Attempt one soft reset + reconfig recovery if bus appeared stuck */
	}

	/* 2. Generate START condition and wait for Master Mode EV5 (SR1.SB == 1) */
	I2C1->CR1 |= I2C1_CR1_START;
	reg_data = I2C_TIMEOUT;
	while (!(I2C1->SR1 & I2C1_SR1_SB) && --reg_data);
	if (!reg_data) return -1;             /* Error -1: Failed to generate START (SCL/SDA likely shorted or stuck LOW) */

	/* 3. Transmit 7-bit INA219 slave address + Write bit (0x40 << 1 = 0x80).
	 *    Writing DR right after reading SR1 automatically clears SB! */
	I2C1->DR = (INA219_I2C_ADDR << 1);
	reg_data = I2C_TIMEOUT;
	while (!(I2C1->SR1 & I2C1_SR1_ADDR) && --reg_data) {
		/* Check Acknowledge Failure (AF) immediately so missing/unpowered INA219 fails fast instead of waiting full timeout */
		if (I2C1->SR1 & I2C1_SR1_AF) {
			I2C1->SR1 &= ~I2C1_SR1_AF;    /* AF flag is cleared only by software writing 0 to it */
			I2C1->CR1 |= I2C1_CR1_STOP;   /* Release I2C bus cleanly */
			return -2;                    /* Error -2: NACK on address (INA219 unpowered, wrong address, or SDA/SCL swapped) */
		}
	}
	if (!reg_data) {
		I2C1->CR1 |= I2C1_CR1_STOP;
		return -3;                        /* Error -3: Timed out waiting for ADDR without NACK (clock stretching or bus hang) */
	}
	/* EV6 clear sequence (RM0390 mandatory): ADDR flag is ONLY cleared by reading SR1 followed by reading SR2! */
	(void)I2C1->SR1;
	(void)I2C1->SR2;

	/* 4. Send INA219 internal register pointer byte (0x00 = Configuration Register) */
	I2C1->DR = INA219_REG_CONFIG;
	reg_data = I2C_TIMEOUT;
	while (!(I2C1->SR1 & I2C1_SR1_TXE) && --reg_data); /* Wait until DR empties into shift register */
	if (!reg_data) {
		I2C1->CR1 |= I2C1_CR1_STOP;
		return -4;                        /* Error -4: Timeout sending CONFIG register pointer byte */
	}

	/* 5. Send 16-bit Config value Big-Endian (MSB first per INA219 I2C protocol): 0x399F */
	uint8_t config_msb = 0x39;            /* High byte: 32V range (BRNG=1), +/-320mV PGA (PG=3), 12-bit BADC */
	uint8_t config_lsb = 0x9F;            /* Low byte: 12-bit SADC (0011b) + Continuous Shunt & Bus mode (111b) */
	I2C1->DR = config_msb;
	reg_data = I2C_TIMEOUT;
	while (!(I2C1->SR1 & I2C1_SR1_TXE) && --reg_data);
	if (!reg_data) {
		I2C1->CR1 |= I2C1_CR1_STOP;
		return -5;                        /* Error -5: Timeout sending CONFIG MSB */
	}

	/* 6. Send Config LSB and wait for BTF (Byte Transfer Finished = both DR and shift register complete + ACKed) */
	I2C1->DR = config_lsb;
	reg_data = I2C_TIMEOUT;
	while (!(I2C1->SR1 & I2C1_SR1_BTF) && --reg_data); /* Wait for BTF (not just TXE) so STOP isn't asserted mid-last-byte! */
	I2C1->CR1 |= I2C1_CR1_STOP;           /* Terminate write transaction cleanly */
	if (!reg_data) 
		return -6;                        /* Error -6: Timeout finishing CONFIG LSB */

	return 0;                             /* INA219 successfully configured */
}


/* ============================================================================
 * INA219_ReadShunt: Read 16-Bit Signed Shunt Voltage Register (0x01)
 * ============================================================================
 * I2C Transaction Sequence:
 *   Phase 1 (Pointer Set - Write): [START] [0x40|W] [0x01]
 *   Phase 2 (2-Byte Read)        : [Re-START] [0x40|R] [MSB + ACK] [LSB + NACK] [STOP]
 *
 * CRITICAL STM32F4 HARDWARE RULE (RM0390 Section 24.3.3 - Master Receiver 2-Byte Method):
 *   Because the STM32F4 I2C RX pipeline buffers 1 byte in DR and 1 byte in the shift
 *   register, reading exactly 2 bytes reliably in polling mode REQUIRES setting:
 *     1) I2C1->CR1 |= POS   (ACK bit controls the *next* byte received, not the current one)
 *     2) I2C1->CR1 &= ~ACK  (prepare NACK for the 2nd byte)
 *   BOTH strictly BEFORE clearing the ADDR flag (reading SR1/SR2)!
 *   Then wait for BTF=1 (meaning MSB is in DR and LSB is in shift reg, and hardware
 *   automatically NACKed LSB), assert STOP, and immediately read DR twice (MSB then LSB).
 */
int INA219_ReadShunt(int16_t *value){
	uint8_t msb = 0, lsb = 0;             /* INA219 outputs 16-bit registers MSB first */
	uint32_t reg_data;

	/* --- Phase 1: Write Register Pointer = INA219_REG_SHUNT (0x01) --- */
	I2C1->CR1 |= I2C1_CR1_START;          /* Issue START condition */
	reg_data = I2C_TIMEOUT;
	while (!(I2C1->SR1 & I2C1_SR1_SB) && --reg_data);
	if (!reg_data) 
		return -1;                        /* Error -1: START timeout */

	I2C1->DR = (INA219_I2C_ADDR << 1);    /* Send 0x40 << 1 = 0x80 (Write) */
	reg_data = I2C_TIMEOUT;
	while (!(I2C1->SR1 & I2C1_SR1_ADDR) && --reg_data) {
		if (I2C1->SR1 & I2C1_SR1_AF) {    /* Sensor NACKed address -> abort immediately */
			I2C1->SR1 &= ~I2C1_SR1_AF;
			I2C1->CR1 |= I2C1_CR1_STOP;
			return -2;                    /* Error -2: Address NACK during pointer write */
		}
	}
	if (!reg_data) { 
		I2C1->CR1 |= I2C1_CR1_STOP; 
		return -3;                        /* Error -3: ADDR timeout during pointer write */
	}
	(void)I2C1->SR1;                      /* Clear ADDR by reading SR1 then SR2 */
	(void)I2C1->SR2; 

	I2C1->DR = INA219_REG_SHUNT;          /* Write register pointer 0x01 (Shunt Voltage) */
	reg_data = I2C_TIMEOUT;
	while (!(I2C1->SR1 & I2C1_SR1_BTF) && --reg_data); /* Wait for BTF so pointer byte finishes shifting before Repeated START */
	if (!reg_data) { 
		I2C1->CR1 |= I2C1_CR1_STOP; 
		return -4;                        /* Error -4: Timeout sending Shunt register pointer */
	}

	/* --- Phase 2: Repeated START for 2-Byte Master Receive --- */
	I2C1->CR1 |= I2C1_CR1_START;          /* Issue Repeated START without releasing bus via STOP */
	reg_data = I2C_TIMEOUT;
	while (!(I2C1->SR1 & I2C1_SR1_SB) && --reg_data);
	if (!reg_data) return -5;             /* Error -5: Repeated START timeout */

	I2C1->DR = (INA219_I2C_ADDR << 1) | 1; /* Send 0x81 (7-bit address 0x40 + Read bit=1) */
	reg_data = I2C_TIMEOUT;
	while (!(I2C1->SR1 & I2C1_SR1_ADDR) && --reg_data) {
		if (I2C1->SR1 & I2C1_SR1_AF) {
			I2C1->SR1 &= ~I2C1_SR1_AF;
			I2C1->CR1 |= I2C1_CR1_STOP;
			return -6;                    /* Error -6: Address NACK during read phase */
		}
	}
	if (!reg_data) { 
		I2C1->CR1 |= I2C1_CR1_STOP; 
		return -7;                        /* Error -7: ADDR timeout during read phase */
	}

	/* RM0390 2-byte reception setup: Set POS=1 and clear ACK=0 BEFORE clearing ADDR!
	 * This guarantees byte 1 (MSB) is ACKed while byte 2 (LSB) is automatically NACKed. */
	I2C1->CR1 |= I2C1_CR1_POS;
	I2C1->CR1 &= ~I2C1_CR1_ACK;
	/* Now clear ADDR (reading SR1 then SR2 releases SCL clock stretching so INA219 clocks out MSB & LSB) */
	(void)I2C1->SR1; 
	(void)I2C1->SR2; 

	/* Wait for BTF=1: indicates BOTH MSB (now sitting in DR) and LSB (now in shift register) have arrived */
	reg_data = I2C_TIMEOUT;
	while (!(I2C1->SR1 & I2C1_SR1_BTF) && --reg_data);
	if (!reg_data) {
		I2C1->CR1 |= I2C1_CR1_STOP;
		I2C1->CR1 &= ~I2C1_CR1_POS;       /* Restore POS=0 so future transfers aren't left in 2-byte POS mode */
		return -8;                        /* Error -8: Timeout waiting for 2 bytes (BTF) */
	}

	/* Generate STOP BEFORE reading DR (RM0390 requirement so hardware doesn't clock a stray 3rd byte) */
	I2C1->CR1 |= I2C1_CR1_STOP;

	/* Drain both buffered bytes in exact order: MSB first, LSB second */
	msb = I2C1->DR;
	lsb = I2C1->DR;

	/* Restore default I2C1 state (POS=0, ACK=1) ready for the next transaction */
	I2C1->CR1 &= ~I2C1_CR1_POS;
	I2C1->CR1 |= I2C1_CR1_ACK;

	/* Reconstruct signed 16-bit two's complement shunt reading (negative = reverse current) */
	*value = (int16_t)((msb << 8) | lsb);
	return 0;
}

/* Global diagnostic copy of last valid raw shunt ADC count (useful for STM32CubeIDE Live Expressions) */
int16_t latest_raw_shunt = 0;

/* ============================================================================
 * INA219_ReadCurrent_mA: Integer Milliamp Readout (1 mA Resolution)
 * ============================================================================
 * Shunt Physics:
 *   - INA219 Shunt Register LSB = 10 uV (fixed by INA219 silicon).
 *   - Board Shunt Resistor R_shunt = 0.1 Ohm.
 *   - Current per LSB = V_shunt / R_shunt = 10 uV / 0.1 Ohm = 100 uA = 0.1 mA.
 *   - Therefore: I_mA = raw_shunt * 0.1 = raw_shunt / 10.
 *   (Note: main.c uses ReadCurrent_uA instead so the PI loop avoids 1 mA quantization steps!)
 */
int INA219_ReadCurrent_mA(int16_t *current_ma){
	int16_t raw_shunt = 0;
	int res = INA219_ReadShunt(&raw_shunt);
	if (res != 0) {
		*current_ma = 0;                  /* Zero output safely on I2C fault */
		return res;
	}
	latest_raw_shunt = raw_shunt;
	// 0.1 ohm shunt resistor: 1 LSB = 10 uV -> 0.1 mA (raw / 10)
	*current_ma = (raw_shunt / 10);
	return 0;
}

/* ============================================================================
 * INA219_ReadCurrent_uA: High-Resolution Microamp Readout (100 uA / LSB)
 * ============================================================================
 * Why ReadCurrent_uA instead of ReadCurrent_mA for PID control?
 *   Dividing raw_shunt by 10 discards 90% of the INA219's ADC precision (e.g., 25.0 mA
 *   and 25.9 mA both truncate to "25 mA"), causing staircase oscillation in the PI loop.
 *   Multiplying by 100 preserves every single ADC count (100 uA resolution) using exact
 *   integer math with zero floating-point division overhead.
 */
int INA219_ReadCurrent_uA(int32_t *current_ua){
	int16_t raw_shunt = 0;
	int res = INA219_ReadShunt(&raw_shunt);
	if (res != 0) {
		*current_ua = 0;                  /* Zero output safely on I2C fault */
		return res;
	}
	latest_raw_shunt = raw_shunt;
	// 1 LSB = 10 uV across 0.1 ohm shunt = 100 uA
	*current_ua = (int32_t)raw_shunt * 100; /* Cast to int32_t BEFORE multiplying to prevent 16-bit signed overflow */
	return 0;
}
