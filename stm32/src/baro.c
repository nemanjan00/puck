/* DPS310 on I2C1, address 0x76 */
#include "baro.h"


#include "clock.h"
#include "i2c.h"

#define ADDR 0x76

#define REG_PSR_B2 0x00
#define REG_TMP_B2 0x03
#define REG_PRS_CFG 0x06
#define REG_TMP_CFG 0x07
#define REG_MEAS_CFG 0x08
#define REG_CFG_REG 0x09
#define REG_RESET 0x0C
#define REG_ID 0x0D
#define REG_COEF 0x10
#define REG_COEF_SRCE 0x28

#define MEAS_COEF_RDY (1 << 7)
#define MEAS_SENSOR_RDY (1 << 6)
#define MEAS_TMP_RDY (1 << 5)
#define MEAS_PRS_RDY (1 << 4)

/* Pressure 16 Hz x16 (P_SHIFT needed above x8), temperature 2 Hz x1 */
#define PRS_CFG ((4 << 4) | 4)
#define KP 253952.0f
#define TMP_CFG_RATE ((1 << 4) | 0)
#define KT 524288.0f

#define POLL_INTERVAL_US 5000

static int ok;
static uint8_t fail_step, fail_val;
static float c0, c1, c00, c10, c01, c11, c20, c21, c30;
static float traw_sc;
static uint32_t last_poll;

static int write_reg(uint8_t reg, uint8_t val)
{
	return i2c1_write(ADDR, reg, val);
}

static int read_regs(uint8_t reg, uint8_t *buf, uint8_t n)
{
	return i2c1_read(ADDR, reg, buf, n);
}

static int32_t twos(uint32_t v, int bits)
{
	if (v & (1u << (bits - 1)))
		return (int32_t)v - (int32_t)(1u << bits);
	return (int32_t)v;
}

static int32_t raw24(const uint8_t *b)
{
	return twos(((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2], 24);
}

int baro_init(void)
{
	i2c1_init();

	uint8_t id = 0;
	if (!read_regs(REG_ID, &id, 1)) {
		fail_step = 1; /* no answer on I2C */
		return 0;
	}
	if (id != 0x10) {
		fail_step = 2; /* wrong chip ID */
		fail_val = id;
		return 0;
	}

	write_reg(REG_RESET, 0x09);
	delay_ms(45);

	uint8_t meas = 0;
	for (int i = 0; i < 50; i++) {
		if (read_regs(REG_MEAS_CFG, &meas, 1) && (meas & MEAS_COEF_RDY) && (meas & MEAS_SENSOR_RDY))
			break;
		delay_ms(2);
	}
	if (!(meas & MEAS_COEF_RDY)) {
		fail_step = 3; /* coefficients never ready */
		fail_val = meas;
		return 0;
	}

	/* Read in chunks: the chip NAKs long reads over I2C */
	uint8_t c[18];
	for (int i = 0; i < 18; i += 6) {
		if (!read_regs(REG_COEF + i, c + i, 6)) {
			fail_step = 4; /* coefficient read failed */
			fail_val = (uint8_t)i;
			return 0;
		}
	}
	c0 = (float)twos(((uint32_t)c[0] << 4) | (c[1] >> 4), 12);
	c1 = (float)twos(((uint32_t)(c[1] & 0x0F) << 8) | c[2], 12);
	c00 = (float)twos(((uint32_t)c[3] << 12) | ((uint32_t)c[4] << 4) | (c[5] >> 4), 20);
	c10 = (float)twos(((uint32_t)(c[5] & 0x0F) << 16) | ((uint32_t)c[6] << 8) | c[7], 20);
	c01 = (float)twos(((uint32_t)c[8] << 8) | c[9], 16);
	c11 = (float)twos(((uint32_t)c[10] << 8) | c[11], 16);
	c20 = (float)twos(((uint32_t)c[12] << 8) | c[13], 16);
	c21 = (float)twos(((uint32_t)c[14] << 8) | c[15], 16);
	c30 = (float)twos(((uint32_t)c[16] << 8) | c[17], 16);

	/* Known DPS310 erratum: temperature reads wrong after reset until this is applied */
	write_reg(0x0E, 0xA5);
	write_reg(0x0F, 0x96);
	write_reg(0x62, 0x02);
	write_reg(0x0E, 0x00);
	write_reg(0x0F, 0x00);

	uint8_t src = 0;
	read_regs(REG_COEF_SRCE, &src, 1);

	write_reg(REG_PRS_CFG, PRS_CFG);
	write_reg(REG_TMP_CFG, (src & 0x80) | TMP_CFG_RATE);
	write_reg(REG_CFG_REG, 0x04); /* P_SHIFT */
	write_reg(REG_MEAS_CFG, 0x07); /* continuous pressure + temperature */

	ok = 1;
	return 1;
}

void baro_failure(uint8_t *step, uint8_t *val)
{
	*step = fail_step;
	*val = fail_val;
}

int baro_ok(void)
{
	return ok;
}

int baro_poll(puck_baro_t *out)
{
	if (!ok)
		return 0;
	uint32_t now = time_us32();
	if (now - last_poll < POLL_INTERVAL_US)
		return 0;
	last_poll = now;

	uint8_t meas;
	if (!read_regs(REG_MEAS_CFG, &meas, 1))
		return 0;

	if (meas & MEAS_TMP_RDY) {
		uint8_t b[3];
		if (read_regs(REG_TMP_B2, b, 3))
			traw_sc = (float)raw24(b) / KT;
	}
	if (!(meas & MEAS_PRS_RDY) || traw_sc == 0.0f)
		return 0;

	uint8_t b[3];
	if (!read_regs(REG_PSR_B2, b, 3))
		return 0;
	float p = (float)raw24(b) / KP;

	out->t_us = time_us();
	out->pressure_pa = c00 + p * (c10 + p * (c20 + p * c30)) + traw_sc * c01 + traw_sc * p * (c11 + p * c21);
	out->temp_c = c0 * 0.5f + c1 * traw_sc;
	return 1;
}
