/*
 * QMC5883L on the Matek M10Q-5883 (I2C1 via the DA/CL pads, address 0x0D).
 * Continuous mode, 50 Hz, +-8 G, 512x oversampling. Values go out raw (in the
 * chip's own axes) as microtesla; it sits near the mounting magnets and the
 * battery, so calibration and any use as a heading happen on the laptop.
 */
#include "mag.h"

#include "clock.h"
#include "i2c.h"

#define ADDR 0x0D

#define REG_DATA 0x00 /* X LSB, X MSB, Y.., Z.. */
#define REG_STATUS 0x06
#define REG_CTRL1 0x09
#define REG_CTRL2 0x0A
#define REG_SET_RESET 0x0B
#define REG_CHIP_ID 0x0D

#define STATUS_DRDY (1 << 0)
#define STATUS_OVL (1 << 1)

/* OSR 512 (00), RNG 8 G (01), ODR 50 Hz (01), MODE continuous (01) */
#define CTRL1 ((0 << 6) | (1 << 4) | (1 << 2) | 1)
#define LSB_PER_GAUSS 3000.0f
#define UT_PER_GAUSS 100.0f

#define POLL_INTERVAL_US 5000

static int ok;
static uint32_t last_poll;

int mag_init(void)
{
	i2c1_init();
	uint8_t id;
	if (!i2c1_read(ADDR, REG_CHIP_ID, &id, 1) || id != 0xFF)
		return 0;

	i2c1_write(ADDR, REG_CTRL2, 0x80); /* soft reset */
	delay_ms(5);
	i2c1_write(ADDR, REG_SET_RESET, 0x01); /* recommended SET/RESET period */
	i2c1_write(ADDR, REG_CTRL2, 0x40); /* roll the read pointer over */
	i2c1_write(ADDR, REG_CTRL1, CTRL1);

	uint8_t ctrl;
	if (!i2c1_read(ADDR, REG_CTRL1, &ctrl, 1) || ctrl != CTRL1)
		return 0;
	ok = 1;
	return 1;
}

int mag_ok(void)
{
	return ok;
}

int mag_poll(puck_mag_t *out)
{
	if (!ok)
		return 0;
	uint32_t now = time_us32();
	if (now - last_poll < POLL_INTERVAL_US)
		return 0;
	last_poll = now;

	uint8_t status;
	if (!i2c1_read(ADDR, REG_STATUS, &status, 1) || !(status & STATUS_DRDY))
		return 0;

	uint8_t d[6];
	if (!i2c1_read(ADDR, REG_DATA, d, sizeof(d)))
		return 0;

	out->t_us = time_us();
	for (int i = 0; i < 3; i++) {
		int16_t raw = (int16_t)(d[2 * i] | (d[2 * i + 1] << 8));
		out->field_ut[i] = (float)raw / LSB_PER_GAUSS * UT_PER_GAUSS;
	}
	out->overflow = (status & STATUS_OVL) ? 1 : 0;
	return 1;
}
