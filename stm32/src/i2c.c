/* I2C1 (PB8 SCL, PB9 SDA): DPS310 barometer and the GPS module's compass */
#include "i2c.h"

#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/i2c.h>
#include <libopencm3/stm32/rcc.h>

#include "clock.h"

#define I2C_TIMEOUT_US 2000

static int initialised;

/*
 * A device can be left mid-byte holding SDA low if we reset during a read
 * (it keeps its power through an STM32 reset). Clock SCL by hand until it
 * lets go, then send a STOP: the standard I2C bus recovery.
 */
static void bus_unstick(void)
{
	rcc_periph_clock_enable(RCC_GPIOB);
	gpio_set(GPIOB, GPIO8 | GPIO9);
	gpio_set_output_options(GPIOB, GPIO_OTYPE_OD, GPIO_OSPEED_2MHZ, GPIO8 | GPIO9);
	gpio_mode_setup(GPIOB, GPIO_MODE_OUTPUT, GPIO_PUPD_PULLUP, GPIO8);
	gpio_mode_setup(GPIOB, GPIO_MODE_INPUT, GPIO_PUPD_PULLUP, GPIO9);
	delay_us(10);
	for (int i = 0; i < 9 && !gpio_get(GPIOB, GPIO9); i++) {
		gpio_clear(GPIOB, GPIO8);
		delay_us(5);
		gpio_set(GPIOB, GPIO8);
		delay_us(5);
	}
	/* STOP: SDA low -> high while SCL is high */
	gpio_mode_setup(GPIOB, GPIO_MODE_OUTPUT, GPIO_PUPD_PULLUP, GPIO9);
	gpio_clear(GPIOB, GPIO9);
	delay_us(5);
	gpio_set(GPIOB, GPIO9);
	delay_us(5);
}

/*
 * Bus first (clock a stuck device free, STOP), then a full reset of the I2C1
 * peripheral: the F4's I2C can latch BUSY when its pins glitch (errata), and
 * only an RCC reset clears that.
 */
void i2c1_recover(void)
{
	bus_unstick();
	rcc_periph_reset_pulse(RST_I2C1);
	gpio_mode_setup(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO8 | GPIO9);
	gpio_set_output_options(GPIOB, GPIO_OTYPE_OD, GPIO_OSPEED_50MHZ, GPIO8 | GPIO9);
	gpio_set_af(GPIOB, GPIO_AF4, GPIO8 | GPIO9);

	i2c_peripheral_disable(I2C1);
	i2c_set_speed(I2C1, i2c_speed_fm_400k, rcc_apb1_frequency / 1000000);
	i2c_peripheral_enable(I2C1);
}

void i2c1_init(void)
{
	if (initialised)
		return;
	initialised = 1;
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_I2C1);
	i2c1_recover();
}

static int wait_flag(volatile uint32_t *reg, uint32_t flag)
{
	uint32_t t = time_us32();
	while (!(*reg & flag)) {
		if (time_us32() - t > I2C_TIMEOUT_US)
			return 0;
	}
	return 1;
}

int i2c1_xfer(uint8_t addr, uint8_t reg, const uint8_t *w, uint8_t wn, uint8_t *r, uint8_t rn)
{
	uint32_t t = time_us32();
	while (I2C_SR2(I2C1) & I2C_SR2_BUSY) {
		if (time_us32() - t > I2C_TIMEOUT_US) {
			i2c1_recover();
			return 0;
		}
	}

	i2c_send_start(I2C1);
	if (!wait_flag(&I2C_SR1(I2C1), I2C_SR1_SB))
		goto fail;
	i2c_send_7bit_address(I2C1, addr, I2C_WRITE);
	if (!wait_flag(&I2C_SR1(I2C1), I2C_SR1_ADDR))
		goto fail;
	(void)I2C_SR2(I2C1);
	i2c_send_data(I2C1, reg);
	if (!wait_flag(&I2C_SR1(I2C1), I2C_SR1_BTF))
		goto fail;
	for (uint8_t i = 0; i < wn; i++) {
		i2c_send_data(I2C1, w[i]);
		if (!wait_flag(&I2C_SR1(I2C1), I2C_SR1_BTF))
			goto fail;
	}

	if (rn) {
		i2c_send_start(I2C1);
		if (!wait_flag(&I2C_SR1(I2C1), I2C_SR1_SB))
			goto fail;
		i2c_send_7bit_address(I2C1, addr, I2C_READ);
		if (rn > 1)
			i2c_enable_ack(I2C1);
		else
			i2c_disable_ack(I2C1);
		if (!wait_flag(&I2C_SR1(I2C1), I2C_SR1_ADDR))
			goto fail;
		(void)I2C_SR2(I2C1);
		for (uint8_t i = 0; i < rn; i++) {
			if (i == rn - 1) {
				i2c_disable_ack(I2C1);
				i2c_send_stop(I2C1);
			}
			if (!wait_flag(&I2C_SR1(I2C1), I2C_SR1_RxNE))
				goto fail;
			r[i] = (uint8_t)i2c_get_data(I2C1);
		}
	} else {
		i2c_send_stop(I2C1);
	}
	return 1;

fail:
	i2c1_recover();
	return 0;
}

int i2c1_write(uint8_t addr, uint8_t reg, uint8_t val)
{
	return i2c1_xfer(addr, reg, &val, 1, 0, 0);
}

int i2c1_read(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n)
{
	return i2c1_xfer(addr, reg, 0, 0, buf, n);
}
