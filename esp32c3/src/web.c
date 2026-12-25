#include "web.h"
#include "gpsd.h"

#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "config.h"
#include "link.h"
#include "net.h"
#include "ota.h"
#include "puck_proto.h"

static const char *TAG = "web";

#define MAX_WS 4

extern const uint8_t index_gz_start[] asm("_binary_index_html_gz_start");
extern const uint8_t index_gz_end[] asm("_binary_index_html_gz_end");

static httpd_handle_t server;
static int ws_fds[MAX_WS];
static SemaphoreHandle_t lock;
static uint8_t batch[WS_BATCH_MAX];
static size_t batch_len;
static volatile int flush_pending;
static uint32_t drops;

typedef struct {
	size_t len;
	uint8_t data[];
} flush_job_t;

static void ws_remove(int fd)
{
	for (int i = 0; i < MAX_WS; i++)
		if (ws_fds[i] == fd)
			ws_fds[i] = 0;
}

static void ws_add(int fd)
{
	for (int i = 0; i < MAX_WS; i++)
		if (ws_fds[i] == fd)
			return;
	for (int i = 0; i < MAX_WS; i++) {
		if (!ws_fds[i]) {
			ws_fds[i] = fd;
			return;
		}
	}
}

static esp_err_t index_get(httpd_req_t *req)
{
	httpd_resp_set_type(req, "text/html");
	httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
	return httpd_resp_send(req, (const char *)index_gz_start, index_gz_end - index_gz_start);
}

static esp_err_t status_get(httpd_req_t *req)
{
	char buf[512];
	uint32_t ip = net_ip();
	snprintf(buf, sizeof(buf),
		"{\"fw\":%d,\"uptime_s\":%lld,\"wifi_mode\":%d,\"ip\":\"%d.%d.%d.%d\",\"rssi\":%d,"
		"\"clients\":%d,\"link_rx_frames\":%lu,\"link_rx_errors\":%lu,\"udp_tx\":%lu,"
		"\"udp_drops\":%lu,\"udp_rx\":%lu,\"ws_drops\":%lu,\"gpsd_clients\":%d,\"gpsd_drops\":%lu,"
		"\"wifi_disconnects\":%lu,\"wifi_last_reason\":%d,\"reset_reason\":%d,\"free_heap\":%lu}",
		FW_VERSION, esp_timer_get_time() / 1000000, net_wifi_mode(), (int)(ip & 0xFF), (int)((ip >> 8) & 0xFF),
		(int)((ip >> 16) & 0xFF), (int)(ip >> 24), net_rssi(), net_clients(), (unsigned long)link_rx_frames(),
		(unsigned long)link_rx_errors(), (unsigned long)net_udp_tx(), (unsigned long)net_udp_drops(),
		(unsigned long)net_udp_rx(), (unsigned long)drops, gpsd_clients(), (unsigned long)gpsd_drops(),
		(unsigned long)net_disconnects(), net_last_disc_reason(), (int)esp_reset_reason(),
		(unsigned long)esp_get_free_heap_size());
	httpd_resp_set_type(req, "application/json");
	httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
	return httpd_resp_sendstr(req, buf);
}

static void restart_soon(void *arg)
{
	esp_restart();
}

static esp_err_t ota_post(httpd_req_t *req)
{
	if (ota_begin(req->content_len) != ESP_OK)
		return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad size");

	static uint8_t buf[2048];
	uint32_t off = 0;
	int timeouts = 0;
	while (off < req->content_len) {
		int n = httpd_req_recv(req, (char *)buf, sizeof(buf));
		if (n == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < OTA_RECV_TIMEOUTS)
			continue;
		timeouts = 0;
		if (n <= 0 || ota_write(off, buf, (size_t)n) != ESP_OK) {
			ota_abort();
			return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "write failed");
		}
		off += (uint32_t)n;
	}
	if (ota_end() != ESP_OK)
		return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "image rejected");

	httpd_resp_sendstr(req, "ok, rebooting\n");
	const esp_timer_create_args_t args = {.callback = restart_soon, .name = "restart"};
	esp_timer_handle_t t;
	esp_timer_create(&args, &t);
	esp_timer_start_once(t, 500000);
	return ESP_OK;
}

static esp_err_t ws_handler(httpd_req_t *req)
{
	if (req->method == HTTP_GET) {
		ws_add(httpd_req_to_sockfd(req));
		return ESP_OK;
	}

	httpd_ws_frame_t f = {0};
	esp_err_t err = httpd_ws_recv_frame(req, &f, 0);
	if (err != ESP_OK)
		return err;
	if (f.type == HTTPD_WS_TYPE_CLOSE) {
		ws_remove(httpd_req_to_sockfd(req));
		return ESP_OK;
	}
	if (f.len == 0 || f.len > PUCK_MAX_FRAME * 4)
		return ESP_OK;
	uint8_t *buf = malloc(f.len);
	if (!buf)
		return ESP_ERR_NO_MEM;
	f.payload = buf;
	err = httpd_ws_recv_frame(req, &f, f.len);
	if (err == ESP_OK && f.type == HTTPD_WS_TYPE_BINARY)
		net_handle_input(buf, f.len);
	free(buf);
	return err;
}

static void on_close(httpd_handle_t hd, int fd)
{
	ws_remove(fd);
	close(fd);
}

/* Runs in the httpd task */
static void flush_work(void *arg)
{
	flush_job_t *job = arg;
	httpd_ws_frame_t f = {
		.type = HTTPD_WS_TYPE_BINARY,
		.payload = job->data,
		.len = job->len,
		.final = true,
	};
	for (int i = 0; i < MAX_WS; i++) {
		int fd = ws_fds[i];
		if (!fd)
			continue;
		if (httpd_ws_get_fd_info(server, fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
			ws_fds[i] = 0;
			continue;
		}
		if (httpd_ws_send_frame_async(server, fd, &f) != ESP_OK) {
			/* Possibly sent in part: the stream is out of step now, so close
			 * it; the page reconnects instead of reading garbage */
			drops++;
			ws_fds[i] = 0;
			httpd_sess_trigger_close(server, fd);
		}
	}
	free(job);
	flush_pending = 0;
}

static void flush_task(void *arg)
{
	for (;;) {
		vTaskDelay(pdMS_TO_TICKS(WS_BATCH_MS));
		if (!web_clients()) {
			xSemaphoreTake(lock, portMAX_DELAY);
			batch_len = 0;
			xSemaphoreGive(lock);
			continue;
		}
		if (flush_pending) {
			/* Client is slow: drop this batch rather than build latency */
			xSemaphoreTake(lock, portMAX_DELAY);
			drops++;
			batch_len = 0;
			xSemaphoreGive(lock);
			continue;
		}
		xSemaphoreTake(lock, portMAX_DELAY);
		flush_job_t *job = batch_len ? malloc(sizeof(flush_job_t) + batch_len) : NULL;
		if (job) {
			job->len = batch_len;
			memcpy(job->data, batch, batch_len);
		}
		batch_len = 0;
		xSemaphoreGive(lock);
		if (!job)
			continue;
		flush_pending = 1;
		if (httpd_queue_work(server, flush_work, job) != ESP_OK) {
			free(job);
			flush_pending = 0;
		}
	}
}

void web_queue(const uint8_t *frame, size_t len)
{
	static uint32_t imu_count;
	if (!server || !web_clients())
		return;
	if (len > 4 && frame[4] == PUCK_MSG_IMU && (imu_count++ % WS_IMU_DIV) != 0)
		return;
	xSemaphoreTake(lock, portMAX_DELAY);
	if (batch_len + len <= sizeof(batch)) {
		memcpy(batch + batch_len, frame, len);
		batch_len += len;
	} else {
		drops++;
	}
	xSemaphoreGive(lock);
}

uint8_t web_clients(void)
{
	uint8_t n = 0;
	for (int i = 0; i < MAX_WS; i++)
		if (ws_fds[i])
			n++;
	return n;
}

uint32_t web_drops(void)
{
	return drops;
}

void web_init(void)
{
	lock = xSemaphoreCreateMutex();
	httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
	cfg.stack_size = 8192;
	cfg.close_fn = on_close;
	cfg.lru_purge_enable = true;
	cfg.max_open_sockets = 7;
	if (httpd_start(&server, &cfg) != ESP_OK) {
		ESP_LOGE(TAG, "httpd failed");
		return;
	}

	const httpd_uri_t uris[] = {
		{.uri = "/", .method = HTTP_GET, .handler = index_get},
		{.uri = "/status", .method = HTTP_GET, .handler = status_get},
		{.uri = "/ota", .method = HTTP_POST, .handler = ota_post},
		{.uri = "/ws", .method = HTTP_GET, .handler = ws_handler, .is_websocket = true},
	};
	for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++)
		httpd_register_uri_handler(server, &uris[i]);

	xTaskCreate(flush_task, "ws_flush", 3072, NULL, 8, NULL);
}
