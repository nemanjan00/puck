#include "link.h"

#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "config.h"
#include "net.h"
#include "puck_proto.h"

static puck_parser_t parser;
static SemaphoreHandle_t tx_lock;
static uint8_t seq;

void handle_c3_command(const uint8_t *frame, size_t len, int from_link);

static void rx_task(void *arg)
{
	static uint8_t buf[512];
	for (;;) {
		int n = uart_read_bytes(LINK_UART, buf, sizeof(buf), pdMS_TO_TICKS(5));
		for (int i = 0; i < n; i++) {
			size_t len = puck_parse(&parser, buf[i]);
			if (!len)
				continue;
			uint8_t type = parser.buf[4];
			if (type < 0x40)
				net_broadcast(parser.buf, len);
			else if (type >= 0xC0)
				handle_c3_command(parser.buf, len, 1);
		}
	}
}

void link_init(void)
{
	tx_lock = xSemaphoreCreateMutex();
	const uart_config_t cfg = {
		.baud_rate = PUCK_LINK_BAUD,
		.data_bits = UART_DATA_8_BITS,
		.parity = UART_PARITY_DISABLE,
		.stop_bits = UART_STOP_BITS_1,
		.flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
		.source_clk = UART_SCLK_DEFAULT,
	};
	ESP_ERROR_CHECK(uart_driver_install(LINK_UART, 8192, 4096, 0, NULL, 0));
	ESP_ERROR_CHECK(uart_param_config(LINK_UART, &cfg));
	ESP_ERROR_CHECK(uart_set_pin(LINK_UART, LINK_TX_PIN, LINK_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
	/* Wake the reader as soon as a few bytes arrive instead of a full FIFO */
	uart_set_rx_full_threshold(LINK_UART, 16);
	uart_set_rx_timeout(LINK_UART, 2);
	xTaskCreate(rx_task, "link_rx", 4096, NULL, 12, NULL);
}

void link_write(const uint8_t *frame, size_t len)
{
	xSemaphoreTake(tx_lock, portMAX_DELAY);
	uart_write_bytes(LINK_UART, frame, len);
	xSemaphoreGive(tx_lock);
}

void link_send(uint8_t type, const void *payload, uint16_t len)
{
	static uint8_t buf[PUCK_HDR_LEN + 64 + PUCK_CRC_LEN];
	if (len > 64)
		return;
	xSemaphoreTake(tx_lock, portMAX_DELAY);
	size_t n = puck_encode(buf, type, seq++, payload, len);
	uart_write_bytes(LINK_UART, buf, n);
	xSemaphoreGive(tx_lock);
}

uint32_t link_rx_frames(void)
{
	return parser.frames;
}

uint32_t link_rx_errors(void)
{
	return parser.errors;
}
