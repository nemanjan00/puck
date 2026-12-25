/*
 * Puck STM32 firmware: timestamps ICM-42688P, DPS310 and u-blox M10 data and
 * streams it as puck frames over USB CDC and UART4 (to the ESP32-C3).
 *
 * USB can also become a transparent bridge to the C3 (for esptool):
 *   - PUCK_CMD_ESP_BRIDGE, or opening the port at 1500 baud, enters it
 *   - the C3 UART then follows the host baud rate
 *   - RTS/DTR drive C3 EN like the usual two-transistor auto-reset circuit
 *   - setting 1200 baud leaves it (resets the STM32)
 */
#include <string.h>

#include <libopencm3/cm3/nvic.h>
#include <libopencm3/cm3/scb.h>
#include <libopencm3/stm32/adc.h>
#include <libopencm3/stm32/exti.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/iwdg.h>
#include <libopencm3/stm32/pwr.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/rtc.h>
#include <libopencm3/stm32/syscfg.h>

#include "puck_proto.h"

#include "baro.h"
#include "board.h"
#include "clock.h"
#include "gps.h"
#include "heading.h"
#include "i2c.h"
#include "imu.h"
#include "layout.h"
#include "mag.h"
#include "uart.h"
#include "usb.h"

#define BRIDGE_ENTER_BAUD 1500
#define BRIDGE_EXIT_BAUD 1200
#define DFU_MAGIC 0xDF00B007u
#define SYSMEM_BASE 0x1FFF0000u

static uint8_t seq;
static uint32_t tx_drops;
static uint8_t reset_cause;
static int bridge;
/* Set from USB callbacks, acted on in the main loop: never re-enter usbd_poll */
static volatile int reboot_pending;
static volatile uint32_t pps_count;
static volatile uint64_t pps_t;
static uint32_t pps_sent;

static uint32_t fault_pc;
static uint8_t last_checkpoint;

/* Backup registers survive a reset: 0 DFU request, 1 fault marker, 2 fault PC, 3 checkpoint */
#define BKP_DFU 0
#define BKP_FAULT 1
#define BKP_FAULT_PC 2
#define BKP_CHECKPOINT 3
#define FAULT_MAGIC 0xFA017000u

static puck_parser_t usb_parser;
static puck_parser_t c3_parser;

/* ---- reboot / DFU ---- */

static void backup_access(void)
{
	rcc_periph_clock_enable(RCC_PWR);
	pwr_disable_backup_domain_write_protect();
}

static void check_dfu_request(void)
{
	backup_access();
	if (RTC_BKPXR(BKP_DFU) != DFU_MAGIC)
		return;
	RTC_BKPXR(BKP_DFU) = 0;

	/* Straight out of reset, clocks untouched: jump into the ROM bootloader */
	rcc_periph_clock_enable(RCC_SYSCFG);
	SYSCFG_MEMRM = 1; /* system flash at 0x0 */
	uint32_t sp = *(volatile uint32_t *)SYSMEM_BASE;
	uint32_t pc = *(volatile uint32_t *)(SYSMEM_BASE + 4);
	__asm__ volatile("msr msp, %0\n bx %1" : : "r"(sp), "r"(pc));
}

static void reboot(int dfu)
{
	if (dfu) {
		backup_access();
		RTC_BKPXR(BKP_DFU) = DFU_MAGIC;
	}
	/* Let the ACK leave first */
	uint32_t t = time_us32();
	while (time_us32() - t < 50000)
		usb_poll();
	scb_reset_system();
}

static void read_reset_cause(void)
{
	reset_cause = (uint8_t)(RCC_CSR >> 24);
	RCC_CSR |= RCC_CSR_RMVF;

	if (RTC_BKPXR(BKP_FAULT) == FAULT_MAGIC)
		fault_pc = RTC_BKPXR(BKP_FAULT_PC);
	RTC_BKPXR(BKP_FAULT) = 0;
	if (reset_cause & (RCC_CSR_IWDGRSTF >> 24))
		last_checkpoint = (uint8_t)RTC_BKPXR(BKP_CHECKPOINT);
}

static inline void checkpoint(uint8_t cp)
{
	RTC_BKPXR(BKP_CHECKPOINT) = cp;
}

void fault_record(uint32_t *frame);
void fault_record(uint32_t *frame)
{
	backup_access();
	RTC_BKPXR(BKP_FAULT) = FAULT_MAGIC;
	RTC_BKPXR(BKP_FAULT_PC) = frame[6];
	scb_reset_system();
}

__attribute__((naked)) void hard_fault_handler(void)
{
	__asm__ volatile(
		"tst lr, #4\n"
		"ite eq\n"
		"mrseq r0, msp\n"
		"mrsne r0, psp\n"
		"b fault_record\n");
}

/* ---- output ---- */

static void emit(uint8_t type, const void *payload, uint16_t len)
{
	static uint8_t buf[PUCK_MAX_FRAME];
	if (bridge)
		return;
	size_t n = puck_encode(buf, type, seq++, payload, len);

	if (usb_configured() && usb_dtr()) {
		if (usb_tx_free() >= n)
			usb_write(buf, n);
		else
			tx_drops++;
	}
	if (uart_tx_free(UART_C3) >= n)
		uart_write(UART_C3, buf, n);
	else
		tx_drops++;
}

static void emit_ack(uint8_t cmd, uint8_t result)
{
	puck_ack_t a = {.cmd = cmd, .result = result};
	emit(PUCK_MSG_ACK, &a, sizeof(a));
}

static void on_ubx(uint64_t t_us, uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len)
{
	static uint8_t buf[sizeof(puck_ubx_hdr_t) + 1000];
	if (len > sizeof(buf) - sizeof(puck_ubx_hdr_t))
		return;
	if (cls == 0x01 && id == 0x07)
		heading_pvt(t_us, payload, len);
	puck_ubx_hdr_t h = {.t_us = t_us, .cls = cls, .id = id};
	memcpy(buf, &h, sizeof(h));
	memcpy(buf + sizeof(h), payload, len);
	emit(PUCK_MSG_UBX, buf, (uint16_t)(sizeof(h) + len));
}

/* ---- C3 enable / bridge ---- */

static void c3_enable(int on)
{
	if (on)
		gpio_set(C3_EN_PORT, C3_EN_PIN);
	else
		gpio_clear(C3_EN_PORT, C3_EN_PIN);
}

static void bridge_enter(uint32_t baud)
{
	bridge = 1;
	uart_set_baud(UART_C3, baud);
	usb_on_control_line(usb_dtr(), usb_rts());
}

void usb_on_line_coding(uint32_t baud)
{
	if (baud == BRIDGE_EXIT_BAUD) {
		reboot_pending = 1;
	} else if (baud == BRIDGE_ENTER_BAUD) {
		if (!bridge)
			bridge_enter(115200);
	} else if (bridge) {
		uart_set_baud(UART_C3, baud);
	}
}

void usb_on_control_line(int dtr, int rts)
{
	if (!bridge)
		return;
	/* esptool auto-reset: EN is pulled low only while RTS && !DTR */
	c3_enable(!(rts && !dtr));
}

/* ---- C3 wiring probe ---- */

/*
 * Pins left alone: USB, SWD, SPI1/IMU, I2C1/baro, USART6/GPS, C3 EN, LED, VBAT.
 * Everything else becomes an input with pull-down while the C3 is switched
 * off and on: a pin wired to a C3 pin that is pulled up or driven at boot
 * reads 0 with the C3 off and 1 (or toggles) with it on.
 */
static const uint32_t probe_ports[3] = {GPIOA, GPIOB, GPIOC};
static const uint16_t probe_skip[3] = {
	(1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 11) | (1 << 12) | (1 << 13) | (1 << 14),
	(1 << 8) | (1 << 9) | (1 << 11),
	(1 << 0) | (1 << 4) | (1 << 6) | (1 << 7) | (1 << 13),
};

static void emit_log(const char *text)
{
	emit(PUCK_MSG_LOG, text, (uint16_t)strlen(text));
}

static void probe_c3(void)
{
	uint32_t moder[3], pupdr[3];
	uint16_t off[3], on[3], toggles[3][16];
	memset(toggles, 0, sizeof(toggles));

	for (int p = 0; p < 3; p++) {
		uint32_t port = probe_ports[p];
		moder[p] = GPIO_MODER(port);
		pupdr[p] = GPIO_PUPDR(port);
		uint16_t pins = (uint16_t)~probe_skip[p];
		gpio_mode_setup(port, GPIO_MODE_INPUT, GPIO_PUPD_PULLDOWN, pins);
	}

	c3_enable(0);
	for (int i = 0; i < 4; i++) {
		iwdg_reset();
		delay_ms(50);
	}
	for (int p = 0; p < 3; p++)
		off[p] = (uint16_t)gpio_port_read(probe_ports[p]);

	c3_enable(1);
	uint16_t last[3];
	for (int p = 0; p < 3; p++)
		last[p] = (uint16_t)gpio_port_read(probe_ports[p]);
	/* 2.5 s covers the ROM banner and the app bringing its UART up */
	uint32_t start = time_us32();
	while (time_us32() - start < 2500000) {
		iwdg_reset();
		for (int p = 0; p < 3; p++) {
			uint16_t now = (uint16_t)gpio_port_read(probe_ports[p]);
			uint16_t changed = (uint16_t)((now ^ last[p]) & ~probe_skip[p]);
			for (int b = 0; b < 16; b++)
				if ((changed & (1 << b)) && toggles[p][b] < 0xFFFF)
					toggles[p][b]++;
			last[p] = now;
		}
	}
	for (int p = 0; p < 3; p++)
		on[p] = (uint16_t)gpio_port_read(probe_ports[p]);

	for (int p = 0; p < 3; p++) {
		GPIO_PUPDR(probe_ports[p]) = pupdr[p];
		GPIO_MODER(probe_ports[p]) = moder[p];
	}

	char line[96];
	for (int p = 0; p < 3; p++) {
		for (int b = 0; b < 16; b++) {
			if (probe_skip[p] & (1 << b))
				continue;
			int o = !!(off[p] & (1 << b)), n = !!(on[p] & (1 << b));
			if (o == n && !toggles[p][b])
				continue;
			int len = 0;
			const char *name = "ABC";
			line[len++] = 'P';
			line[len++] = name[p];
			if (b >= 10)
				line[len++] = (char)('0' + b / 10);
			line[len++] = (char)('0' + b % 10);
			const char *mid = ": off ";
			for (const char *c = mid; *c; c++)
				line[len++] = *c;
			line[len++] = (char)('0' + o);
			const char *mid2 = " on ";
			for (const char *c = mid2; *c; c++)
				line[len++] = *c;
			line[len++] = (char)('0' + n);
			const char *mid3 = " edges ";
			for (const char *c = mid3; *c; c++)
				line[len++] = *c;
			uint16_t t = toggles[p][b];
			char digits[6];
			int d = 0;
			do {
				digits[d++] = (char)('0' + t % 10);
				t /= 10;
			} while (t);
			while (d)
				line[len++] = digits[--d];
			line[len] = 0;
			emit_log(line);
		}
	}
	emit_log("probe done");
}

/* ---- commands ---- */

static void handle_command(const uint8_t *frame, size_t total)
{
	uint8_t type = frame[4];
	uint16_t len = (uint16_t)(frame[2] | (frame[3] << 8));
	const uint8_t *p = frame + PUCK_HDR_LEN;

	switch (type) {
	case PUCK_CMD_TIMESYNC: {
		puck_timesync_t ts = {.dev_t_us = time_us()};
		if (len >= 8)
			memcpy(&ts.host_t, p, 8);
		emit(PUCK_MSG_TIMESYNC, &ts, sizeof(ts));
		break;
	}
	case PUCK_CMD_IMU_RATE: {
		uint16_t hz = len >= 2 ? (uint16_t)(p[0] | (p[1] << 8)) : 200;
		imu_set_rate(hz);
		emit_ack(type, 0);
		break;
	}
	case PUCK_CMD_GPS_UBX:
		gps_send_raw(p, len);
		emit_ack(type, 0);
		break;
	case PUCK_CMD_REBOOT:
		emit_ack(type, 0);
		reboot(len >= 1 && p[0] == PUCK_REBOOT_DFU);
		break;
	case PUCK_CMD_ESP_BRIDGE: {
		uint32_t baud = 115200;
		if (len >= 4)
			memcpy(&baud, p, 4);
		emit_ack(type, 0);
		uint32_t t = time_us32();
		while (time_us32() - t < 20000)
			usb_poll();
		bridge_enter(baud);
		break;
	}
	case PUCK_CMD_PROBE_C3:
		probe_c3();
		break;
	case PUCK_CMD_STM_BEGIN:
		/* Updates are done by the bootloader: hand over, the host sends BEGIN again */
		emit_ack(type, PUCK_ACK_REBOOTING);
		backup_access();
		RTC_BKPXR(BKP_BL_REQUEST) = BL_REQUEST_MAGIC;
		reboot(0);
		break;
	case PUCK_CMD_ESP_EN:
		if (len >= 1 && p[0] == 2) {
			c3_enable(0);
			delay_ms(50);
			c3_enable(1);
		} else {
			c3_enable(len >= 1 && p[0]);
		}
		emit_ack(type, 0);
		break;
	default:
		emit_ack(type, 0xFF);
		break;
	}
	(void)total;
}

static void poll_usb_rx(void)
{
	uint8_t b;
	while (usb_read(&b)) {
		if (bridge) {
			while (!uart_tx_free(UART_C3))
				;
			uart_write(UART_C3, &b, 1);
			continue;
		}
		size_t n = puck_parse(&usb_parser, b);
		if (!n)
			continue;
		uint8_t type = usb_parser.buf[4];
		if (type >= 0xC0) {
			/* For the C3: pass it on */
			if (uart_tx_free(UART_C3) >= n)
				uart_write(UART_C3, usb_parser.buf, n);
			else
				tx_drops++;
		} else if (type >= 0x80) {
			handle_command(usb_parser.buf, n);
		}
	}
}

static void poll_c3_rx(void)
{
	uint8_t b;
	if (bridge) {
		uint8_t chunk[64];
		size_t n = 0;
		while (n < sizeof(chunk) && usb_tx_free() > n && uart_read(UART_C3, &b, 0))
			chunk[n++] = b;
		if (n)
			usb_write(chunk, n);
		return;
	}
	while (uart_read(UART_C3, &b, 0)) {
		size_t n = puck_parse(&c3_parser, b);
		if (!n)
			continue;
		uint8_t type = c3_parser.buf[4];
		if (type >= 0x80 && type < 0xC0) {
			/* Command from the network, relayed by the C3 */
			handle_command(c3_parser.buf, n);
		} else if (type >= 0x40 && type < 0x80) {
			/* C3 reply/status: only USB needs it, the C3 already sent it out */
			if (usb_configured() && usb_dtr() && usb_tx_free() >= n)
				usb_write(c3_parser.buf, n);
		}
	}
}

/* ---- PPS on R2 (PA3) ---- */

static void pps_init(void)
{
	gpio_mode_setup(PPS_PORT, GPIO_MODE_INPUT, GPIO_PUPD_PULLDOWN, PPS_PIN);
	exti_select_source(EXTI3, PPS_PORT);
	exti_set_trigger(EXTI3, EXTI_TRIGGER_RISING);
	exti_enable_request(EXTI3);
	nvic_set_priority(NVIC_EXTI3_IRQ, 1 << 4);
	nvic_enable_irq(NVIC_EXTI3_IRQ);
}

void exti3_isr(void)
{
	pps_t = time_us();
	exti_reset_request(EXTI3);
	pps_count++;
}

static void poll_pps(void)
{
	if (pps_sent == pps_count)
		return;
	nvic_disable_irq(NVIC_EXTI3_IRQ);
	puck_pps_t p = {.t_us = pps_t, .count = pps_count};
	nvic_enable_irq(NVIC_EXTI3_IRQ);
	pps_sent = p.count;
	emit(PUCK_MSG_PPS, &p, sizeof(p));
}

/* ---- battery ---- */

static void adc_init(void)
{
	rcc_periph_clock_enable(RCC_ADC1);
	gpio_mode_setup(VBAT_PORT, GPIO_MODE_ANALOG, GPIO_PUPD_NONE, VBAT_PIN);
	adc_power_off(ADC1);
	adc_disable_scan_mode(ADC1);
	adc_set_single_conversion_mode(ADC1);
	adc_set_sample_time(ADC1, VBAT_ADC_CH, ADC_SMPR_SMP_480CYC);
	uint8_t ch[] = {VBAT_ADC_CH};
	adc_set_regular_sequence(ADC1, 1, ch);
	adc_power_on(ADC1);
	delay_us(10);
}

static uint16_t vbat_mv(void)
{
	adc_start_conversion_regular(ADC1);
	while (!adc_eoc(ADC1))
		;
	uint32_t raw = adc_read_regular(ADC1);
	return (uint16_t)(raw * 3300u / 4095u * VBAT_SCALE_X100 / 100u);
}

/* ---- status ---- */

static void send_status(void)
{
	puck_status_t s = {0};
	s.t_us = time_us();
	s.flags = (imu_ok() ? PUCK_ST_IMU_OK : 0) | (gps_ok() ? PUCK_ST_GPS_OK : 0) |
		(gps_configured() ? PUCK_ST_GPS_CFG : 0) | (baro_ok() ? PUCK_ST_BARO_OK : 0) | (mag_ok() ? PUCK_ST_MAG_OK : 0) |
		(usb_dtr() ? PUCK_ST_USB : 0);
	s.gps_baud = gps_baud();
	s.imu_samples = imu_samples();
	s.imu_gaps = imu_gaps();
	s.ubx_frames = gps_frames();
	s.ubx_errors = gps_errors();
	s.link_rx_frames = c3_parser.frames + usb_parser.frames;
	s.link_rx_errors = c3_parser.errors + usb_parser.errors + uart_overruns(UART_C3) + uart_overruns(UART_GPS);
	s.tx_drops = tx_drops;
	s.vbat_mv = vbat_mv();
	s.imu_rate_hz = imu_rate();
	s.reset_cause = reset_cause;
	s.fw_version = FW_VERSION;
	s.fault_pc = fault_pc;
	s.last_checkpoint = last_checkpoint;
	emit(PUCK_MSG_STATUS, &s, sizeof(s));

	if (!baro_ok()) {
		static const char hex[] = "0123456789abcdef";
		uint8_t step, val;
		baro_failure(&step, &val);
		char msg[] = "baro: init failed, step ?, value 0x??";
		msg[24] = (char)('0' + step);
		msg[35] = hex[val >> 4];
		msg[36] = hex[val & 15];
		emit(PUCK_MSG_LOG, msg, sizeof(msg) - 1);
	}
}

static void led_update(void)
{
	/* Solid blink 1 Hz with GNSS, fast blink without, steady on in bridge mode */
	uint32_t t = time_us32() / 1000;
	int on;
	if (bridge)
		on = 1;
	else if (gps_ok())
		on = (t % 1000) < 100;
	else
		on = (t % 200) < 100;
	if (on)
		gpio_clear(LED_PORT, LED_PIN);
	else
		gpio_set(LED_PORT, LED_PIN);
}

int main(void)
{
	/* We run at APP_BASE, behind the bootloader */
	SCB_VTOR = APP_BASE;
	check_dfu_request();
	backup_access();
	read_reset_cause();

	/* 84 MHz is plenty and saves ~20 mA; APB1/APB2/USB clocks match the 168 MHz setup */
	rcc_clock_setup_pll(&rcc_hse_8mhz_3v3[RCC_CLOCK_3V3_84MHZ]);
	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_SYSCFG);

	gpio_set(LED_PORT, LED_PIN);
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);
	gpio_set(C3_EN_PORT, C3_EN_PIN);
	gpio_mode_setup(C3_EN_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, C3_EN_PIN);

	clock_init();
	usb_init();
	uart_init(UART_C3, PUCK_LINK_BAUD);
	adc_init();
	pps_init();
	imu_init();
	imu_set_rate(200);
	baro_init();
	mag_init();
	gps_init(on_ubx);

	uint32_t last_status = time_us32();
	uint32_t last_att = last_status;

	iwdg_set_period_ms(500);
	iwdg_start();

	for (;;) {
		iwdg_reset();
		checkpoint(1);
		usb_poll();
		if (reboot_pending)
			reboot(0);
		checkpoint(2);
		poll_usb_rx();
		checkpoint(3);
		poll_c3_rx();
		if (bridge) {
			led_update();
			continue;
		}

		checkpoint(4);
		gps_poll();
		poll_pps();

		checkpoint(5);
		puck_imu_t s;
		while (imu_pop(&s)) {
			heading_imu(&s);
			emit(PUCK_MSG_IMU, &s, sizeof(s));
		}
		if (time_us32() - last_att >= 1000000 / ATT_HZ) {
			last_att = time_us32();
			puck_att_t att;
			heading_get(&att);
			emit(PUCK_MSG_ATT, &att, sizeof(att));
		}

		checkpoint(6);
		puck_baro_t b;
		if (baro_poll(&b))
			emit(PUCK_MSG_BARO, &b, sizeof(b));

		puck_mag_t m;
		if (mag_poll(&m))
			emit(PUCK_MSG_MAG, &m, sizeof(m));

		checkpoint(7);
		if (time_us32() - last_status >= 1000000) {
			last_status += 1000000;
			send_status();
			/* A barometer that didn't come up gets another go every 2 s */
			static uint8_t baro_retries;
			if (!baro_ok() && (last_status / 1000000) % 2 == 0 && baro_retries < 30) {
				baro_retries++;
				i2c1_recover();
				baro_init();
			}
		}
		led_update();
	}
}
