// SPDX-License-Identifier: GPL-3.0-or-later
#include "common.h"

#ifdef USE_SPIN32
#include <libopencm3/stm32/i2c.h>

// STSPIN32G4 gate driver on I2C3. The address is already shifted for SADD.
#define GD_ADDR 0x8e
#define GD_POWMNG 0x01
#define GD_LOGIC 0x02
#define GD_READY 0x07
#define GD_NFAULT 0x08
#define GD_CLEAR 0x09
#define GD_LOCK 0x0b
#define GD_RESET 0x0c
#define GD_STATUS 0x80

// TIM6 is available during early initialization, before SysTick starts.
static void timer_start(unsigned ticks) {
	TIM6_CR1 = 0;
	TIM6_PSC = CLK_KHZ / 10 - 1; // 100 us
	TIM6_ARR = ticks - 1;
	TIM6_EGR = TIM_EGR_UG;
	TIM6_SR = ~TIM_SR_UIF;
	TIM6_CR1 = TIM_CR1_CEN | TIM_CR1_OPM;
}

static void wait_i2c(uint32_t flag) {
	while (TIM6_CR1 & TIM_CR1_CEN) {
		uint32_t status = I2C_ISR(I2C3);
		if (status & (I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO | I2C_ISR_OVR)) break;
		if (status & flag) return;
	}
	// Do not start PWM with an unconfigured gate driver.
	hard_fault_handler();
}

static void select_reg(uint8_t reg, int write) {
	timer_start(100); // 10 ms for the entire transaction
	I2C_ICR(I2C3) = I2C_ICR_STOPCF;
	I2C_CR2(I2C3) = GD_ADDR | I2C_CR2_START | (write ?
		(2 << I2C_CR2_NBYTES_SHIFT) | I2C_CR2_AUTOEND : (1 << I2C_CR2_NBYTES_SHIFT));
	wait_i2c(I2C_ISR_TXIS);
	I2C_TXDR(I2C3) = reg;
}

static void write_reg(uint8_t reg, uint8_t value) {
	select_reg(reg, 1);
	wait_i2c(I2C_ISR_TXIS);
	I2C_TXDR(I2C3) = value;
	wait_i2c(I2C_ISR_STOPF);
}

static uint8_t read_reg(uint8_t reg) {
	select_reg(reg, 0);
	wait_i2c(I2C_ISR_TC);
	I2C_CR2(I2C3) = GD_ADDR | I2C_CR2_START | I2C_CR2_RD_WRN |
		(1 << I2C_CR2_NBYTES_SHIFT) | I2C_CR2_AUTOEND;
	wait_i2c(I2C_ISR_RXNE);
	uint8_t value = I2C_RXDR(I2C3);
	wait_i2c(I2C_ISR_STOPF);
	return value;
}

static void update_reg(uint8_t reg, uint8_t mask, uint8_t value) {
	uint8_t data = (read_reg(reg) & ~mask) | value;
	write_reg(reg, data);
	if ((read_reg(reg) ^ data) & mask) hard_fault_handler();
}

static void lock_regs(int lock) {
	write_reg(GD_LOCK, lock ? 0xdd : 0x2d);
	if ((read_reg(GD_STATUS) >> 7) != lock) hard_fault_handler();
}

void stspin32g4_init(void) {
	// WAKE and the six PWM pins are already set up by init().
	rcc_periph_clock_enable(RCC_I2C3);
	gpio_set_output_options(GPIOC, GPIO_OTYPE_OD, GPIO_OSPEED_LOW, GPIO8 | GPIO9);
	gpio_set_af(GPIOC, GPIO_AF8, GPIO8 | GPIO9);
	gpio_mode_setup(GPIOC, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO8 | GPIO9); // SCL, SDA
	timer_start(3500); // Allow 350 ms after WAKE, as on the NBD boards
	while (TIM6_CR1 & TIM_CR1_CEN);
	I2C_CR1(I2C3) = 0;
	I2C_TIMINGR(I2C3) = 0x50916e9f; // 168 MHz peripheral clock
	I2C_CR1(I2C3) = I2C_CR1_PE;

	lock_regs(0);
	write_reg(GD_RESET, 0xff);
	lock_regs(0);
	// Internal 12 V VCC and 3.3 V unless the board provides external rails.
#if defined(STSPIN32G4_VCC_EXTERNAL) && STSPIN32G4_VCC_EXTERNAL
	update_reg(GD_POWMNG, 0x20, 0x20);
#else
	update_reg(GD_POWMNG, 0x23, 0x02);
#endif
#if defined(STSPIN32G4_3V3_EXTERNAL) && STSPIN32G4_3V3_EXTERNAL
	update_reg(GD_POWMNG, 0x40, 0x40);
#else
	update_reg(GD_POWMNG, 0x40, 0);
#endif
	update_reg(GD_LOGIC, 0x0c, 0); // 6 us VDS deglitch
	update_reg(GD_NFAULT, 0x05, 0x05); // Report VCC undervoltage and VDS faults
	update_reg(GD_READY, 0x01, 0); // VCC undervoltage routed to nFAULT only
	lock_regs(1);
	write_reg(GD_CLEAR, 0xff);
	TIM6_CR1 = 0;
	TIM6_SR = 0;
}
#endif
