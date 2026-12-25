/*
 * Puck ESP32-C3 firmware: bridges the STM32 puck stream to WiFi.
 *
 *   STM32 frames (0x00-0x3F) -> every UDP client on port 4210 (one frame per
 *                               datagram) and WebSocket clients on /ws
 *   host frames  (0x80-0xBF) -> STM32
 *   host frames  (0xC0-0xFF) -> handled here (OTA, WiFi config, reboot)
 *
 * Commands can also arrive from the STM32 link, relayed from its USB port.
 */
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "soc/rtc_cntl_reg.h"

#include "config.h"
#include "link.h"
#include "net.h"
#include "ota.h"
#include "puck_proto.h"
#include "web.h"
#include "gpsd.h"

static const char *TAG = "puck";

static void reply(int from_link, uint8_t type, const void *payload, uint16_t len)
{
	if (from_link) {
		link_send(type, payload, len);
		return;
	}
	static uint8_t seq;
	uint8_t *buf = malloc(PUCK_HDR_LEN + len + PUCK_CRC_LEN);
	if (!buf)
		return;
	size_t n = puck_encode(buf, type, seq++, payload, len);
	net_broadcast(buf, n);
	free(buf);
}

/* Scanning blocks for seconds, so it gets its own task */
static void scan_task(void *arg)
{
	int from_link = (int)(intptr_t)arg;
	uint8_t *buf = malloc(PUCK_MAX_PAYLOAD);
	if (buf) {
		size_t n = net_scan(buf, PUCK_MAX_PAYLOAD);
		reply(from_link, PUCK_MSG_C3_SCAN, buf, (uint16_t)n);
		free(buf);
	}
	vTaskDelete(NULL);
}

static void ack(int from_link, uint8_t cmd, esp_err_t err)
{
	puck_ack_t a = {.cmd = cmd, .result = err == ESP_OK ? 0 : 1};
	reply(from_link, PUCK_MSG_C3_ACK, &a, sizeof(a));
}

static void restart_task(void *arg)
{
	vTaskDelay(pdMS_TO_TICKS(300));
	esp_restart();
}

void handle_c3_command(const uint8_t *frame, size_t total, int from_link)
{
	uint8_t type = frame[4];
	uint16_t len = (uint16_t)(frame[2] | (frame[3] << 8));
	const uint8_t *p = frame + PUCK_HDR_LEN;
	(void)total;

	switch (type) {
	case PUCK_CMD_C3_PING:
		ack(from_link, type, ESP_OK);
		break;
	case PUCK_CMD_C3_OTA_BEGIN: {
		uint32_t size = 0;
		if (len >= 4)
			memcpy(&size, p, 4);
		ack(from_link, type, ota_begin(size));
		break;
	}
	case PUCK_CMD_C3_OTA_DATA: {
		if (len < 4) {
			ack(from_link, type, ESP_ERR_INVALID_ARG);
			break;
		}
		uint32_t off;
		memcpy(&off, p, 4);
		ack(from_link, type, ota_write(off, p + 4, len - 4));
		break;
	}
	case PUCK_CMD_C3_OTA_END: {
		esp_err_t err = ota_end();
		ack(from_link, type, err);
		if (err == ESP_OK)
			xTaskCreate(restart_task, "restart", 2048, NULL, 5, NULL);
		break;
	}
	case PUCK_CMD_C3_REBOOT:
		ack(from_link, type, ESP_OK);
		xTaskCreate(restart_task, "restart", 2048, NULL, 5, NULL);
		break;
	case PUCK_CMD_C3_WIFI: {
		/* mode, ssid\0, pass\0 */
		char ssid[33] = {0}, pass[65] = {0};
		if (len < 1) {
			ack(from_link, type, ESP_ERR_INVALID_ARG);
			break;
		}
		const char *s = (const char *)p + 1;
		size_t rest = len - 1;
		size_t sl = strnlen(s, rest);
		if (sl < sizeof(ssid))
			memcpy(ssid, s, sl);
		if (sl + 1 < rest) {
			const char *pw = s + sl + 1;
			size_t pl = strnlen(pw, rest - sl - 1);
			if (pl < sizeof(pass))
				memcpy(pass, pw, pl);
		}
		ack(from_link, type, net_save_wifi(p[0], ssid, pass) ? ESP_OK : ESP_FAIL);
		xTaskCreate(restart_task, "restart", 2048, NULL, 5, NULL);
		break;
	}
	case PUCK_CMD_C3_SCAN:
		xTaskCreate(scan_task, "scan", 4096, (void *)(intptr_t)from_link, 5, NULL);
		break;
	case PUCK_CMD_C3_DOWNLOAD:
		/* Reboot into the ROM serial bootloader (listens on UART0 / USB) */
		ack(from_link, type, ESP_OK);
		vTaskDelay(pdMS_TO_TICKS(100));
		REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
		esp_restart();
		break;
	default:
		ack(from_link, type, ESP_ERR_NOT_SUPPORTED);
		break;
	}
}

static void status_task(void *arg)
{
	for (;;) {
		vTaskDelay(pdMS_TO_TICKS(1000));
		puck_c3_status_t s = {
			.uptime_us = (uint64_t)esp_timer_get_time(),
			.uart_rx_frames = link_rx_frames(),
			.uart_rx_errors = link_rx_errors(),
			.udp_tx = net_udp_tx(),
			.udp_drops = net_udp_drops() + web_drops(),
			.udp_rx = net_udp_rx(),
			.rssi = net_rssi(),
			.wifi_mode = net_wifi_mode(),
			.clients = net_clients(),
			.fw_version = FW_VERSION,
			.ip = net_ip(),
		};
		/* To the network, and to the STM32 so USB sees it too */
		reply(0, PUCK_MSG_C3_STATUS, &s, sizeof(s));
		reply(1, PUCK_MSG_C3_STATUS, &s, sizeof(s));
	}
}

#ifdef PUCK_CRASH_TEST
/* Rollback test only (build with -DPUCK_CRASH_TEST): crash before the image
 * is confirmed, so the bootloader must go back to the previous slot. */
static void crash_task(void *arg)
{
	vTaskDelay(pdMS_TO_TICKS(3000));
	ESP_LOGE(TAG, "PUCK_CRASH_TEST: crashing on purpose before confirmation");
	abort();
}
#endif

void app_main(void)
{
	esp_err_t err = nvs_flash_init();
	if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		nvs_flash_erase();
		nvs_flash_init();
	}

	link_init();
	net_init();
	web_init();
	gpsd_init();
	ota_confirm_later();
	xTaskCreate(status_task, "status", 3072, NULL, 5, NULL);
	ESP_LOGI(TAG, "puck c3 fw %d up", FW_VERSION);
#ifdef PUCK_CRASH_TEST
	xTaskCreate(crash_task, "crash", 2048, NULL, 5, NULL);
#endif
}
