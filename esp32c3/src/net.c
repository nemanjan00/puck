#include "net.h"
#include "gpsd.h"

#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "nvs.h"

#include "config.h"
#include "link.h"
#include "puck_proto.h"
#include "web.h"

static const char *TAG = "net";

#define GOT_IP_BIT BIT0

typedef struct {
	struct sockaddr_in addr;
	int64_t last_seen_us;
} client_t;

static int sock = -1;
static client_t clients[MAX_UDP_CLIENTS];
static portMUX_TYPE clients_lock = portMUX_INITIALIZER_UNLOCKED;
static EventGroupHandle_t events;
static esp_netif_t *netif_sta, *netif_ap;
static uint8_t wifi_mode;
static uint32_t udp_tx, udp_drops, udp_rx;
static uint32_t disconnects;
static uint8_t last_disc_reason;
static int64_t ip_lost_us;

void handle_c3_command(const uint8_t *frame, size_t len, int from_link);

static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
	if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
		esp_wifi_connect();
	} else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
		wifi_event_sta_disconnected_t *e = data;
		if (xEventGroupGetBits(events) & GOT_IP_BIT) {
			disconnects++;
			ip_lost_us = esp_timer_get_time();
		}
		last_disc_reason = e->reason;
		ESP_LOGW(TAG, "disconnected, reason %d", e->reason);
		xEventGroupClearBits(events, GOT_IP_BIT);
		esp_wifi_connect();
	} else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
		ip_event_got_ip_t *e = data;
		ESP_LOGI(TAG, "got ip " IPSTR, IP2STR(&e->ip_info.ip));
		xEventGroupSetBits(events, GOT_IP_BIT);
	}
}

/*
 * Every 10 s in client mode: if the network has been gone for
 * STA_LOST_RESTART_S despite the reconnect loop, restart (the STM32 keeps
 * running; a reboot also retries, then falls back to the AP).
 */
static void sta_watchdog(void *arg)
{
	if (wifi_mode != 2 || (xEventGroupGetBits(events) & GOT_IP_BIT))
		return;
	if (!ip_lost_us)
		ip_lost_us = esp_timer_get_time();
	if (esp_timer_get_time() - ip_lost_us > STA_LOST_RESTART_S * 1000000LL) {
		ESP_LOGE(TAG, "no network for %d s (last reason %d): restarting", STA_LOST_RESTART_S, last_disc_reason);
		esp_restart();
	}
}

static void start_ap(void)
{
	uint8_t mac[6];
	esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
	wifi_config_t ap = {
		.ap = {
			.channel = AP_CHANNEL,
			.password = AP_PASS,
			.max_connection = 4,
			.authmode = WIFI_AUTH_WPA2_PSK,
		},
	};
	int n = snprintf((char *)ap.ap.ssid, sizeof(ap.ap.ssid), AP_SSID_PREFIX "%02x%02x", mac[4], mac[5]);
	ap.ap.ssid_len = (uint8_t)n;

	esp_wifi_stop();
	ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
	ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
	ESP_ERROR_CHECK(esp_wifi_start());
	wifi_mode = 1;
	ESP_LOGI(TAG, "AP %s / %s", ap.ap.ssid, AP_PASS);
}

static int load_sta(wifi_config_t *sta)
{
	nvs_handle_t h;
	if (nvs_open("wifi", NVS_READONLY, &h) != ESP_OK)
		return 0;
	uint8_t mode = 0;
	size_t ssid_len = sizeof(sta->sta.ssid), pass_len = sizeof(sta->sta.password);
	int ok = nvs_get_u8(h, "mode", &mode) == ESP_OK && mode == 2 &&
		nvs_get_str(h, "ssid", (char *)sta->sta.ssid, &ssid_len) == ESP_OK &&
		nvs_get_str(h, "pass", (char *)sta->sta.password, &pass_len) == ESP_OK;
	nvs_close(h);
	return ok;
}

int net_save_wifi(uint8_t mode, const char *ssid, const char *pass)
{
	nvs_handle_t h;
	if (nvs_open("wifi", NVS_READWRITE, &h) != ESP_OK)
		return 0;
	int ok = nvs_set_u8(h, "mode", mode) == ESP_OK && nvs_set_str(h, "ssid", ssid) == ESP_OK &&
		nvs_set_str(h, "pass", pass) == ESP_OK && nvs_commit(h) == ESP_OK;
	nvs_close(h);
	return ok;
}

static void wifi_start(void)
{
	events = xEventGroupCreate();
	ESP_ERROR_CHECK(esp_netif_init());
	ESP_ERROR_CHECK(esp_event_loop_create_default());
	netif_sta = esp_netif_create_default_wifi_sta();
	netif_ap = esp_netif_create_default_wifi_ap();

	wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
	ESP_ERROR_CHECK(esp_wifi_init(&cfg));
	ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
	ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi_event, NULL));
	ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_wifi_event, NULL));

	wifi_config_t sta = {0};
	if (load_sta(&sta)) {
		ESP_LOGI(TAG, "connecting to %s", sta.sta.ssid);
		ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
		ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
		ESP_ERROR_CHECK(esp_wifi_start());
		wifi_mode = 2;
		EventBits_t b = xEventGroupWaitBits(events, GOT_IP_BIT, pdFALSE, pdTRUE, pdMS_TO_TICKS(STA_TIMEOUT_MS));
		if (!(b & GOT_IP_BIT)) {
			/* Never lock ourselves out: fall back to our own AP */
			ESP_LOGW(TAG, "STA failed, falling back to AP");
			esp_event_handler_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi_event);
			start_ap();
		}
	} else {
		start_ap();
	}

	/* Power save adds 100+ ms of latency on received packets */
	esp_wifi_set_ps(WIFI_PS_NONE);
	esp_wifi_set_max_tx_power(wifi_mode == 2 ? WIFI_TX_POWER_STA_QDBM : WIFI_TX_POWER_AP_QDBM);

	if (wifi_mode == 2) {
		static esp_timer_handle_t t;
		const esp_timer_create_args_t args = {.callback = sta_watchdog, .name = "sta_wd"};
		esp_timer_create(&args, &t);
		esp_timer_start_periodic(t, 10000000ULL);
	}
}

static void udp_task(void *arg)
{
	static uint8_t buf[PUCK_MAX_FRAME];
	for (;;) {
		struct sockaddr_in from;
		socklen_t fl = sizeof(from);
		int n = recvfrom(sock, buf, sizeof(buf), 0, (struct sockaddr *)&from, &fl);
		if (n <= 0)
			continue;
		udp_rx++;

		/* Any datagram registers (or refreshes) its sender as a client */
		int64_t now = esp_timer_get_time();
		portENTER_CRITICAL(&clients_lock);
		int slot = -1, oldest = 0;
		for (int i = 0; i < MAX_UDP_CLIENTS; i++) {
			if (clients[i].last_seen_us && clients[i].addr.sin_addr.s_addr == from.sin_addr.s_addr &&
				clients[i].addr.sin_port == from.sin_port) {
				slot = i;
				break;
			}
			if (clients[i].last_seen_us < clients[oldest].last_seen_us)
				oldest = i;
		}
		if (slot < 0)
			slot = oldest;
		clients[slot].addr = from;
		clients[slot].last_seen_us = now;
		portEXIT_CRITICAL(&clients_lock);

		net_handle_input(buf, (size_t)n);
	}
}

void net_handle_input(const uint8_t *data, size_t len)
{
	/*
	 * UDP datagrams and WebSocket messages always carry whole frames, so a
	 * parser per call is enough and keeps the UDP and httpd tasks apart.
	 */
	puck_parser_t parser = {0};
	for (size_t i = 0; i < len; i++) {
		size_t n = puck_parse(&parser, data[i]);
		if (!n)
			continue;
		uint8_t type = parser.buf[4];
		if (type >= 0xC0)
			handle_c3_command(parser.buf, n, 0);
		else if (type >= 0x80)
			link_write(parser.buf, n);
	}
}

static void udp_send(const uint8_t *data, size_t len)
{
	if (sock < 0 || !len)
		return;
	int64_t now = esp_timer_get_time();
	client_t snapshot[MAX_UDP_CLIENTS];
	portENTER_CRITICAL(&clients_lock);
	memcpy(snapshot, clients, sizeof(snapshot));
	portEXIT_CRITICAL(&clients_lock);

	for (int i = 0; i < MAX_UDP_CLIENTS; i++) {
		if (!snapshot[i].last_seen_us || now - snapshot[i].last_seen_us > CLIENT_TIMEOUT_MS * 1000LL)
			continue;
		int r = sendto(sock, data, len, MSG_DONTWAIT, (struct sockaddr *)&snapshot[i].addr, sizeof(snapshot[i].addr));
		if (r < 0)
			udp_drops++;
		else
			udp_tx++;
	}
}

static uint8_t udp_batch[UDP_BATCH_MAX];
static size_t udp_batch_len;
static SemaphoreHandle_t udp_lock;

/* Caller holds udp_lock */
static void udp_flush_locked(void)
{
	udp_send(udp_batch, udp_batch_len);
	udp_batch_len = 0;
}

static void udp_flush_task(void *arg)
{
	for (;;) {
		vTaskDelay(pdMS_TO_TICKS(UDP_BATCH_MS));
		xSemaphoreTake(udp_lock, portMAX_DELAY);
		udp_flush_locked();
		xSemaphoreGive(udp_lock);
	}
}

void net_broadcast(const uint8_t *frame, size_t len)
{
	if (UDP_BATCH_MS == 0 || len > UDP_BATCH_MAX || !udp_lock) {
		udp_send(frame, len);
	} else {
		xSemaphoreTake(udp_lock, portMAX_DELAY);
		if (udp_batch_len + len > UDP_BATCH_MAX)
			udp_flush_locked();
		memcpy(udp_batch + udp_batch_len, frame, len);
		udp_batch_len += len;
		xSemaphoreGive(udp_lock);
	}
	web_queue(frame, len);
	gpsd_feed(frame, len);
}

void net_init(void)
{
	wifi_start();

	sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
	struct sockaddr_in addr = {
		.sin_family = AF_INET,
		.sin_port = htons(PUCK_UDP_PORT),
		.sin_addr.s_addr = htonl(INADDR_ANY),
	};
	bind(sock, (struct sockaddr *)&addr, sizeof(addr));
	/* Low-latency traffic class: maps to the WMM voice queue */
	int tos = 0xC0;
	setsockopt(sock, IPPROTO_IP, IP_TOS, &tos, sizeof(tos));
	xTaskCreate(udp_task, "udp", 4096, NULL, 10, NULL);
	if (UDP_BATCH_MS > 0) {
		udp_lock = xSemaphoreCreateMutex();
		xTaskCreate(udp_flush_task, "udp_flush", 3072, NULL, 9, NULL);
	}
}

size_t net_scan(uint8_t *out, size_t max)
{
	enum { MAX_RESULTS = 20 };
	wifi_mode_t mode;
	esp_wifi_get_mode(&mode);
	if (mode == WIFI_MODE_AP)
		esp_wifi_set_mode(WIFI_MODE_APSTA);

	uint16_t found = 0;
	static wifi_ap_record_t records[MAX_RESULTS];
	if (esp_wifi_scan_start(NULL, true) == ESP_OK) {
		found = MAX_RESULTS;
		esp_wifi_scan_get_ap_records(&found, records);
	}
	if (mode == WIFI_MODE_AP)
		esp_wifi_set_mode(WIFI_MODE_AP);

	/* Records come strongest first; keep as many as fit */
	size_t n = 1;
	uint8_t count = 0;
	for (uint16_t i = 0; i < found; i++) {
		size_t ssid_len = strnlen((const char *)records[i].ssid, sizeof(records[i].ssid));
		if (n + 4 + ssid_len > max)
			break;
		out[n++] = (uint8_t)records[i].rssi;
		out[n++] = records[i].primary;
		out[n++] = (uint8_t)records[i].authmode;
		out[n++] = (uint8_t)ssid_len;
		memcpy(out + n, records[i].ssid, ssid_len);
		n += ssid_len;
		count++;
	}
	out[0] = count;
	return n;
}

uint8_t net_wifi_mode(void)
{
	return wifi_mode;
}

uint32_t net_disconnects(void)
{
	return disconnects;
}

uint8_t net_last_disc_reason(void)
{
	return last_disc_reason;
}

int net_up(void)
{
	if (wifi_mode == 1)
		return 1;
	return wifi_mode == 2 && (xEventGroupGetBits(events) & GOT_IP_BIT);
}

uint32_t net_ip(void)
{
	esp_netif_ip_info_t info = {0};
	esp_netif_get_ip_info(wifi_mode == 2 ? netif_sta : netif_ap, &info);
	return info.ip.addr;
}

int8_t net_rssi(void)
{
	if (wifi_mode != 2)
		return 0;
	int rssi = 0;
	esp_wifi_sta_get_rssi(&rssi);
	return (int8_t)rssi;
}

uint8_t net_clients(void)
{
	int64_t now = esp_timer_get_time();
	uint8_t n = 0;
	for (int i = 0; i < MAX_UDP_CLIENTS; i++)
		if (clients[i].last_seen_us && now - clients[i].last_seen_us <= CLIENT_TIMEOUT_MS * 1000LL)
			n++;
	return n + web_clients();
}

uint32_t net_udp_tx(void)
{
	return udp_tx;
}

uint32_t net_udp_drops(void)
{
	return udp_drops;
}

uint32_t net_udp_rx(void)
{
	return udp_rx;
}
