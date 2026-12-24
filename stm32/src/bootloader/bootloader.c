/*
 * Puck STM32 bootloader (flash sector 0): updates the application over UART4,
 * i.e. from the network through the ESP32-C3, which forwards puck frames.
 *
 * At start:
 *   1. A verified image waiting in staging is copied over the application
 *      (vector table last) and marked applied.
 *   2. Unless the application asked for update mode (RTC backup register),
 *      a valid application is started.
 *   3. Otherwise: update mode. STM_BEGIN erases staging, STM_DATA writes it,
 *      STM_END checks the CRC-32, seals the header and resets into step 1.
 *
 * Polled I/O, no interrupts, so handing over to the application is simple.
 * Recovery if all else fails: BOOT button + USB DFU (ROM, untouchable).
 */
#include <string.h>

#include <libopencm3/cm3/scb.h>
#include <libopencm3/stm32/flash.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/pwr.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/rtc.h>
#include <libopencm3/stm32/usart.h>

#include "puck_proto.h"

#include "../board.h"
#include "../layout.h"

#define VECTORS_LAST 1024u /* copied last, so a half copy never looks bootable */
#define ANNOUNCE_LOOPS 4000000u

static uint8_t seq;
static uint32_t expect_len, expect_crc, received;
static int receiving;

/* ---- CRC-32 (IEEE, same as zlib.crc32) ---- */

static uint32_t crc32(const uint8_t *p, uint32_t n)
{
	uint32_t crc = 0xFFFFFFFFu;
	while (n--) {
		crc ^= *p++;
		for (int i = 0; i < 8; i++)
			crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
	}
	return ~crc;
}

/* ---- UART4, polled ---- */

static void uart_init(void)
{
	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_UART4);
	gpio_mode_setup(C3_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, C3_TX_PIN | C3_RX_PIN);
	gpio_set_af(C3_PORT, GPIO_AF8, C3_TX_PIN | C3_RX_PIN);
	usart_set_baudrate(C3_UART, PUCK_LINK_BAUD);
	usart_set_databits(C3_UART, 8);
	usart_set_stopbits(C3_UART, USART_STOPBITS_1);
	usart_set_parity(C3_UART, USART_PARITY_NONE);
	usart_set_flow_control(C3_UART, USART_FLOWCONTROL_NONE);
	usart_set_mode(C3_UART, USART_MODE_TX_RX);
	usart_enable(C3_UART);
}

static void uart_send(const uint8_t *p, size_t n)
{
	while (n--)
		usart_send_blocking(C3_UART, *p++);
	while (!(USART_SR(C3_UART) & USART_SR_TC))
		;
}

static int uart_poll(uint8_t *b)
{
	uint32_t sr = USART_SR(C3_UART);
	if (!(sr & (USART_SR_RXNE | USART_SR_ORE)))
		return 0;
	*b = (uint8_t)USART_DR(C3_UART); /* also clears an overrun */
	return (sr & USART_SR_RXNE) != 0;
}

static void emit(uint8_t type, const void *payload, uint16_t len)
{
	static uint8_t buf[PUCK_HDR_LEN + 64 + PUCK_CRC_LEN];
	if (len > 64)
		return;
	uart_send(buf, puck_encode(buf, type, seq++, payload, len));
}

static void ack(uint8_t cmd, uint8_t result)
{
	puck_ack_t a = {.cmd = cmd, .result = result};
	emit(PUCK_MSG_ACK, &a, sizeof(a));
}

static void announce(void)
{
	static const char msg[] = "puck bootloader: update mode";
	emit(PUCK_MSG_LOG, msg, sizeof(msg) - 1);
}

/* ---- flash ---- */

static const stage_hdr_t *stage_hdr(void)
{
	return (const stage_hdr_t *)STAGE_BASE;
}

static int app_valid(void)
{
	uint32_t sp = *(volatile uint32_t *)APP_BASE;
	uint32_t pc = *(volatile uint32_t *)(APP_BASE + 4);
	return sp >= 0x20000000u && sp <= 0x20020000u && (sp & 3u) == 0 &&
		pc >= APP_BASE && pc < APP_BASE + APP_SIZE && (pc & 1u);
}

static void erase_app(void)
{
	for (uint8_t s = APP_FIRST_SECTOR; s <= APP_LAST_SECTOR; s++)
		flash_erase_sector(s, FLASH_CR_PROGRAM_X32);
}

/* Staged image verified -> application; returns 1 if it was applied */
static int apply_staging(void)
{
	const stage_hdr_t *h = stage_hdr();
	if (h->magic != STAGE_MAGIC || h->applied != STAGE_NOT_APPLIED || h->len == 0 || h->len > IMAGE_MAX)
		return 0;
	if (crc32((const uint8_t *)STAGE_IMAGE, h->len) != h->crc)
		return 0;

	flash_unlock();
	flash_clear_status_flags();
	erase_app();
	uint32_t head = h->len < VECTORS_LAST ? h->len : VECTORS_LAST;
	if (h->len > head)
		flash_program(APP_BASE + head, (const uint8_t *)(STAGE_IMAGE + head), h->len - head);
	flash_program(APP_BASE, (const uint8_t *)STAGE_IMAGE, head);

	int ok = crc32((const uint8_t *)APP_BASE, h->len) == h->crc;
	if (ok)
		flash_program_word(STAGE_BASE + offsetof(stage_hdr_t, applied), 0);
	else
		flash_erase_sector(APP_FIRST_SECTOR, FLASH_CR_PROGRAM_X32); /* no half-good app; retry next boot */
	flash_lock();
	return ok;
}

static void handle(const uint8_t *frame)
{
	uint8_t type = frame[4];
	uint16_t len = (uint16_t)(frame[2] | (frame[3] << 8));
	const uint8_t *p = frame + PUCK_HDR_LEN;

	switch (type) {
	case PUCK_CMD_STM_BEGIN: {
		if (len < 8) {
			ack(type, PUCK_ACK_ERROR);
			break;
		}
		memcpy(&expect_len, p, 4);
		memcpy(&expect_crc, p + 4, 4);
		if (expect_len == 0 || expect_len > IMAGE_MAX) {
			ack(type, PUCK_ACK_BAD_SIZE);
			break;
		}
		flash_unlock();
		flash_clear_status_flags();
		flash_erase_sector(STAGE_SECTOR, FLASH_CR_PROGRAM_X32);
		flash_lock();
		received = 0;
		receiving = 1;
		ack(type, PUCK_ACK_OK);
		break;
	}
	case PUCK_CMD_STM_DATA: {
		uint32_t off;
		if (!receiving || len < 4) {
			ack(type, PUCK_ACK_ERROR);
			break;
		}
		memcpy(&off, p, 4);
		uint32_t n = len - 4u;
		if (off + n <= received) { /* a resend of what we have */
			ack(type, PUCK_ACK_OK);
			break;
		}
		if (off != received || off + n > expect_len) {
			ack(type, PUCK_ACK_BAD_SIZE);
			break;
		}
		flash_unlock();
		flash_program(STAGE_IMAGE + off, p + 4, n);
		flash_lock();
		received += n;
		ack(type, PUCK_ACK_OK);
		break;
	}
	case PUCK_CMD_STM_END: {
		if (!receiving || received != expect_len) {
			ack(type, PUCK_ACK_BAD_SIZE);
			break;
		}
		if (crc32((const uint8_t *)STAGE_IMAGE, expect_len) != expect_crc) {
			ack(type, PUCK_ACK_BAD_CRC);
			break;
		}
		flash_unlock();
		flash_program_word(STAGE_BASE + offsetof(stage_hdr_t, len), expect_len);
		flash_program_word(STAGE_BASE + offsetof(stage_hdr_t, crc), expect_crc);
		flash_program_word(STAGE_BASE + offsetof(stage_hdr_t, magic), STAGE_MAGIC);
		flash_lock();
		ack(type, PUCK_ACK_OK);
		scb_reset_system(); /* next boot applies it */
		break;
	}
	case PUCK_CMD_REBOOT:
		ack(type, PUCK_ACK_OK);
		scb_reset_system();
		break;
	default:
		break; /* C3 status and everything else */
	}
}

static void jump_to_app(void)
{
	/* Leave the chip as reset found it: HSI clock, UART4 off */
	rcc_periph_reset_pulse(RST_UART4);
	rcc_periph_clock_disable(RCC_UART4);
	rcc_osc_on(RCC_HSI);
	rcc_wait_for_osc_ready(RCC_HSI);
	rcc_set_sysclk_source(RCC_CFGR_SW_HSI);
	rcc_wait_for_sysclk_status(RCC_HSI);
	rcc_osc_off(RCC_PLL);

	SCB_VTOR = APP_BASE;
	uint32_t sp = *(volatile uint32_t *)APP_BASE;
	uint32_t pc = *(volatile uint32_t *)(APP_BASE + 4);
	__asm__ volatile("msr msp, %0\n bx %1" : : "r"(sp), "r"(pc));
}

int main(void)
{
	rcc_periph_clock_enable(RCC_PWR);
	pwr_disable_backup_domain_write_protect();
	int requested = RTC_BKPXR(BKP_BL_REQUEST) == BL_REQUEST_MAGIC;
	RTC_BKPXR(BKP_BL_REQUEST) = 0;

	if (!requested) {
		apply_staging();
		if (app_valid())
			jump_to_app();
	}

	/* Update mode */
	rcc_clock_setup_pll(&rcc_hse_8mhz_3v3[RCC_CLOCK_3V3_84MHZ]);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_GPIOC);
	gpio_set(C3_EN_PORT, C3_EN_PIN); /* keep the C3 (our link) running */
	gpio_mode_setup(C3_EN_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, C3_EN_PIN);
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);
	uart_init();
	announce();

	static puck_parser_t parser;
	uint32_t loops = 0;
	for (;;) {
		uint8_t b;
		if (uart_poll(&b)) {
			size_t n = puck_parse(&parser, b);
			if (n)
				handle(parser.buf);
		}
		if (++loops >= ANNOUNCE_LOOPS) {
			loops = 0;
			gpio_toggle(LED_PORT, LED_PIN); /* slow blink: update mode */
			if (!receiving)
				announce();
		}
	}
}
