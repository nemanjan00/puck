#include "imu.h"

#include <libopencm3/cm3/nvic.h>
#include <libopencm3/stm32/exti.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/spi.h>
#include <libopencm3/stm32/syscfg.h>

#include "board.h"
#include "clock.h"

/* Bank 0 registers */
#define REG_DEVICE_CONFIG 0x11
#define REG_INT_CONFIG 0x14
#define REG_TEMP_DATA1 0x1D
#define REG_INTF_CONFIG0 0x4C
#define REG_PWR_MGMT0 0x4E
#define REG_GYRO_CONFIG0 0x4F
#define REG_ACCEL_CONFIG0 0x50
#define REG_GYRO_ACCEL_CONFIG0 0x52
#define REG_INT_CONFIG1 0x64
#define REG_INT_SOURCE0 0x65
#define REG_WHO_AM_I 0x75
#define REG_BANK_SEL 0x76

#define WHO_AM_I_42688P 0x47

/* +-500 dps, 1 kHz: a car rarely yaws faster than 100 dps, but potholes spike */
#define GYRO_CONFIG ((2 << 5) | 0x06)
#define GYRO_LSB_PER_DPS 65.5f
/* +-8 g, 1 kHz */
#define ACCEL_CONFIG ((1 << 5) | 0x06)
#define ACCEL_LSB_PER_G 4096.0f

#define DEG2RAD 0.017453292519943295f
#define G 9.80665f

#define QUEUE_LEN 16

static int ok;
static volatile uint16_t rate_hz = 200;
static volatile uint16_t decim = IMU_ODR_HZ / 200;

/* Accumulator, only touched by the ISR */
static int32_t acc_sum[3], gyro_sum[3], temp_sum;
static uint8_t acc_n;
static uint64_t last_t, window_start_t;

static puck_imu_t queue[QUEUE_LEN];
static volatile uint32_t q_head, q_tail;
static volatile uint32_t samples, gaps;

static void cs(int active)
{
	if (active)
		gpio_clear(IMU_CS_PORT, IMU_CS_PIN);
	else
		gpio_set(IMU_CS_PORT, IMU_CS_PIN);
}

static uint8_t xfer(uint8_t b)
{
	return (uint8_t)spi_xfer(IMU_SPI, b);
}

static void write_reg(uint8_t reg, uint8_t val)
{
	cs(1);
	xfer(reg & 0x7F);
	xfer(val);
	cs(0);
	delay_us(10);
}

static void read_regs(uint8_t reg, uint8_t *buf, uint8_t n)
{
	cs(1);
	xfer(reg | 0x80);
	for (uint8_t i = 0; i < n; i++)
		buf[i] = xfer(0);
	cs(0);
}

static uint8_t read_reg(uint8_t reg)
{
	uint8_t v;
	read_regs(reg, &v, 1);
	return v;
}

static void spi_setup(void)
{
	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_SPI1);

	gpio_mode_setup(IMU_SCK_PORT, GPIO_MODE_AF, GPIO_PUPD_NONE, IMU_SCK_PIN | IMU_MISO_PIN | IMU_MOSI_PIN);
	gpio_set_output_options(IMU_SCK_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, IMU_SCK_PIN | IMU_MOSI_PIN);
	gpio_set_af(IMU_SCK_PORT, GPIO_AF5, IMU_SCK_PIN | IMU_MISO_PIN | IMU_MOSI_PIN);

	gpio_set(IMU_CS_PORT, IMU_CS_PIN);
	gpio_mode_setup(IMU_CS_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, IMU_CS_PIN);
	gpio_set_output_options(IMU_CS_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, IMU_CS_PIN);

	/* Mode 3, APB2 84 MHz / 8 = 10.5 MHz (chip allows 24 MHz) */
	spi_init_master(IMU_SPI, SPI_CR1_BAUDRATE_FPCLK_DIV_8, SPI_CR1_CPOL_CLK_TO_1_WHEN_IDLE,
		SPI_CR1_CPHA_CLK_TRANSITION_2, SPI_CR1_DFF_8BIT, SPI_CR1_MSBFIRST);
	spi_enable_software_slave_management(IMU_SPI);
	spi_set_nss_high(IMU_SPI);
	spi_enable(IMU_SPI);
}

static void exti_setup(void)
{
	rcc_periph_clock_enable(RCC_SYSCFG);
	gpio_mode_setup(IMU_INT_PORT, GPIO_MODE_INPUT, GPIO_PUPD_PULLDOWN, IMU_INT_PIN);
	exti_select_source(EXTI4, IMU_INT_PORT);
	exti_set_trigger(EXTI4, EXTI_TRIGGER_RISING);
	exti_enable_request(EXTI4);
	nvic_set_priority(NVIC_EXTI4_IRQ, 2 << 4);
	nvic_enable_irq(NVIC_EXTI4_IRQ);
}

int imu_init(void)
{
	spi_setup();
	delay_ms(50);

	write_reg(REG_BANK_SEL, 0);
	write_reg(REG_DEVICE_CONFIG, 0x01);
	delay_ms(2);

	if (read_reg(REG_WHO_AM_I) != WHO_AM_I_42688P)
		return 0;

	/* Big endian sensor data, SPI only */
	write_reg(REG_INTF_CONFIG0, 0x33);
	/* INT1 push-pull, active high, pulsed */
	write_reg(REG_INT_CONFIG, 0x03);
	/* 100 us pulse, deassert on, async reset off (required for INT to work) */
	write_reg(REG_INT_CONFIG1, 0x00);
	write_reg(REG_GYRO_CONFIG0, GYRO_CONFIG);
	write_reg(REG_ACCEL_CONFIG0, ACCEL_CONFIG);
	/* UI filters: default ODR/4 bandwidth for both */
	write_reg(REG_GYRO_ACCEL_CONFIG0, 0x11);
	/* Data ready on INT1 */
	write_reg(REG_INT_SOURCE0, 0x08);
	/* Gyro + accel low-noise mode, temperature on */
	write_reg(REG_PWR_MGMT0, 0x0F);
	delay_ms(50);

	if (read_reg(REG_GYRO_CONFIG0) != GYRO_CONFIG || read_reg(REG_ACCEL_CONFIG0) != ACCEL_CONFIG)
		return 0;

	ok = 1;
	exti_setup();
	return 1;
}

int imu_ok(void)
{
	return ok;
}

uint16_t imu_set_rate(uint16_t hz)
{
	if (hz == 0 || hz > IMU_ODR_HZ)
		hz = 200;
	uint16_t d = IMU_ODR_HZ / hz;
	if (d > 255)
		d = 255;
	nvic_disable_irq(NVIC_EXTI4_IRQ);
	decim = d;
	rate_hz = IMU_ODR_HZ / d;
	/* Drop the partial window: leftover sums divided by the new count would
	 * give one sample up to 5x too large */
	acc_n = 0;
	temp_sum = 0;
	for (int i = 0; i < 3; i++)
		acc_sum[i] = gyro_sum[i] = 0;
	nvic_enable_irq(NVIC_EXTI4_IRQ);
	return rate_hz;
}

uint16_t imu_rate(void)
{
	return rate_hz;
}

int imu_pop(puck_imu_t *out)
{
	if (q_head == q_tail)
		return 0;
	*out = queue[q_tail % QUEUE_LEN];
	__asm__ volatile("" ::: "memory");
	q_tail++;
	return 1;
}

uint32_t imu_samples(void)
{
	return samples;
}

uint32_t imu_gaps(void)
{
	return gaps;
}

static inline int16_t be16(const uint8_t *p)
{
	return (int16_t)((p[0] << 8) | p[1]);
}

void exti4_isr(void)
{
	uint64_t t = time_us();
	exti_reset_request(EXTI4);

	uint8_t d[14];
	read_regs(REG_TEMP_DATA1, d, sizeof(d));
	samples++;

	/* More than 1.5 sample periods since the last one: we missed data-ready */
	if (last_t && t - last_t > 1500000 / IMU_ODR_HZ)
		gaps++;
	if (acc_n == 0)
		window_start_t = last_t ? last_t : t - 1000000 / IMU_ODR_HZ;
	last_t = t;

	temp_sum += be16(&d[0]);
	for (int i = 0; i < 3; i++) {
		acc_sum[i] += be16(&d[2 + 2 * i]);
		gyro_sum[i] += be16(&d[8 + 2 * i]);
	}

	if (++acc_n < decim)
		return;

	if (q_head - q_tail < QUEUE_LEN) {
		puck_imu_t *o = &queue[q_head % QUEUE_LEN];
		float n = (float)acc_n;
		o->t_us = t;
		o->dt_us = (uint32_t)(t - window_start_t);
		o->n = acc_n;
		for (int i = 0; i < 3; i++) {
			o->gyro[i] = (float)gyro_sum[i] / n / GYRO_LSB_PER_DPS * DEG2RAD;
			o->accel[i] = (float)acc_sum[i] / n / ACCEL_LSB_PER_G * G;
		}
		/* Datasheet: T = raw / 132.48 + 25 */
		o->temp_cdeg = (int16_t)(((float)temp_sum / n / 132.48f + 25.0f) * 100.0f);
		__asm__ volatile("" ::: "memory");
		q_head++;
	}

	acc_n = 0;
	temp_sum = 0;
	for (int i = 0; i < 3; i++)
		acc_sum[i] = gyro_sum[i] = 0;
}
