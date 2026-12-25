/*
 * gpsd-compatible JSON server on TCP 2947, so DF software (dlcr_rdf's
 * "GPSD Server", cgps, OpenCPN, ...) can use the puck directly.
 *
 * Speaks the subset of the gpsd protocol clients use: VERSION on connect,
 * ?WATCH (answers DEVICES + WATCH, then streams), ?POLL, ?VERSION, ?DEVICES.
 * TPV comes from every NAV-PVT (10 Hz), SKY from NAV-SAT (1 Hz), ATT from
 * the STM32's gyro + GNSS heading (10 Hz).
 */
#include "gpsd.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

#include "config.h"
#include "puck_proto.h"

static const char *TAG = "gpsd";

#define DEVICE "puck"

static struct {
	int fd;
	int watch;
	char line[128];
	size_t line_len;
} clients[GPSD_MAX_CLIENTS];

static SemaphoreHandle_t lock;
static char last_tpv[640];
static uint32_t drops;

/* --- sending ------------------------------------------------------------ */

static void close_client_locked(int i)
{
	if (clients[i].fd >= 0)
		close(clients[i].fd);
	clients[i].fd = -1;
	clients[i].watch = 0;
	clients[i].line_len = 0;
}

/* A partial line would corrupt the JSON stream: close instead of resuming */
static void send_locked(int i, const char *s, size_t len)
{
	if (clients[i].fd < 0)
		return;
	if (send(clients[i].fd, s, len, MSG_DONTWAIT) != (ssize_t)len) {
		drops++;
		close_client_locked(i);
	}
}

static void send_watchers(const char *s, size_t len)
{
	xSemaphoreTake(lock, portMAX_DELAY);
	for (int i = 0; i < GPSD_MAX_CLIENTS; i++)
		if (clients[i].watch)
			send_locked(i, s, len);
	xSemaphoreGive(lock);
}

/* --- UBX to gpsd JSON ---------------------------------------------------- */

static int32_t i32(const uint8_t *p)
{
	int32_t v;
	memcpy(&v, p, 4);
	return v;
}

static uint32_t u32(const uint8_t *p)
{
	uint32_t v;
	memcpy(&v, p, 4);
	return v;
}

static uint16_t u16(const uint8_t *p)
{
	return (uint16_t)(p[0] | (p[1] << 8));
}

/* "2026-12-25T10:00:00.100Z", or "" when the receiver has no valid UTC */
static void pvt_time(const uint8_t *b, char *out, size_t max)
{
	if ((b[11] & 0x03) != 0x03) {
		out[0] = 0;
		return;
	}
	int32_t nano = i32(b + 16);
	int ms = nano > 0 ? (int)(nano / 1000000) : 0;
	snprintf(out, max, "%04u-%02u-%02uT%02u:%02u:%02u.%03dZ", u16(b + 4), b[6], b[7], b[8], b[9], b[10], ms);
}

static void on_nav_pvt(const uint8_t *b)
{
	char t[32];
	pvt_time(b, t, sizeof(t));
	uint8_t fix_type = b[20];
	int fix_ok = b[21] & 0x01;
	int mode = 1;
	if (fix_ok && fix_type == 2)
		mode = 2;
	else if (fix_ok && (fix_type == 3 || fix_type == 4))
		mode = 3;

	char tpv[sizeof(last_tpv)];
	int n = snprintf(tpv, sizeof(tpv), "{\"class\":\"TPV\",\"device\":\"" DEVICE "\",\"mode\":%d", mode);
	if (t[0])
		n += snprintf(tpv + n, sizeof(tpv) - n, ",\"time\":\"%s\",\"ept\":%.3f", t, u32(b + 12) * 1e-9);
	if (mode >= 2) {
		double speed = u32(b + 60) * 1e-3;
		n += snprintf(tpv + n, sizeof(tpv) - n,
			      ",\"lat\":%.7f,\"lon\":%.7f,\"eph\":%.2f,\"speed\":%.3f,\"eps\":%.3f"
			      ",\"track\":%.2f,\"epd\":%.2f,\"velN\":%.3f,\"velE\":%.3f,\"sats\":%u",
			      i32(b + 28) * 1e-7, i32(b + 24) * 1e-7, u32(b + 40) * 1e-3, speed, u32(b + 68) * 1e-3,
			      i32(b + 64) * 1e-5, u32(b + 72) * 1e-5, i32(b + 48) * 1e-3, i32(b + 52) * 1e-3, b[23]);
	}
	if (mode == 3)
		n += snprintf(tpv + n, sizeof(tpv) - n,
			      ",\"altHAE\":%.3f,\"altMSL\":%.3f,\"alt\":%.3f,\"epv\":%.2f,\"climb\":%.3f,\"velD\":%.3f",
			      i32(b + 32) * 1e-3, i32(b + 36) * 1e-3, i32(b + 36) * 1e-3, u32(b + 44) * 1e-3,
			      -i32(b + 56) * 1e-3, i32(b + 56) * 1e-3);
	if (n >= (int)sizeof(tpv) - 3)
		return;
	n += snprintf(tpv + n, sizeof(tpv) - n, "}\r\n");

	xSemaphoreTake(lock, portMAX_DELAY);
	memcpy(last_tpv, tpv, (size_t)n + 1);
	xSemaphoreGive(lock);
	send_watchers(tpv, (size_t)n);
}

/* gpsd's PRN numbering per constellation */
static int prn(uint8_t gnss, uint8_t sv)
{
	switch (gnss) {
	case 2: return 300 + sv;  /* Galileo */
	case 3: return 400 + sv;  /* BeiDou */
	case 5: return 192 + sv;  /* QZSS */
	case 6: return 64 + sv;   /* GLONASS */
	default: return sv;       /* GPS 1-32, SBAS 120-158 */
	}
}

static void on_nav_sat(const uint8_t *b, size_t len)
{
	static char sky[3072];
	int count = b[5];
	int used = 0;
	int n = snprintf(sky, sizeof(sky), "{\"class\":\"SKY\",\"device\":\"" DEVICE "\",\"satellites\":[");
	for (int i = 0; i < count && 8 + 12 * (size_t)i + 12 <= len; i++) {
		const uint8_t *s = b + 8 + 12 * i;
		int in_use = (u32(s + 8) & 0x08) != 0;
		used += in_use;
		n += snprintf(sky + n, sizeof(sky) - n,
			      "%s{\"PRN\":%d,\"gnssid\":%u,\"svid\":%u,\"el\":%d,\"az\":%d,\"ss\":%u,\"used\":%s}",
			      i ? "," : "", prn(s[0], s[1]), s[0], s[1], (int8_t)s[3], (int16_t)u16(s + 4), s[2],
			      in_use ? "true" : "false");
		if (n >= (int)sizeof(sky) - 64)
			return;
	}
	n += snprintf(sky + n, sizeof(sky) - n, "],\"nSat\":%d,\"uSat\":%d}\r\n", count, used);
	send_watchers(sky, (size_t)n);
}

static const char *ATT_SOURCES[] = {"none", "gnss", "gyro"};

/* gpsd ATT: heading (omitted until there is one), pitch, roll, rot (deg/min);
 * puck_* fields are ours (gpsd clients ignore unknown keys) */
static void on_att(const puck_att_t *a)
{
	static uint8_t div;
	if (div++ % 2)
		return; /* 20 Hz in, 10 Hz out */
	char att[320];
	int n = snprintf(att, sizeof(att), "{\"class\":\"ATT\",\"device\":\"" DEVICE "\"");
	if (a->source != PUCK_ATT_NONE && !isnan(a->heading_deg))
		n += snprintf(att + n, sizeof(att) - n, ",\"heading\":%.2f,\"puck_heading_acc\":%.2f", a->heading_deg,
			      a->heading_acc_deg);
	n += snprintf(att + n, sizeof(att) - n,
		      ",\"pitch\":%.2f,\"roll\":%.2f,\"rot\":%.1f,\"puck_source\":\"%s\",\"puck_stationary\":%s,"
		      "\"puck_gyro_bias\":%.4f,\"puck_t_us\":%llu}\r\n",
		      a->pitch_deg, a->roll_deg, a->yaw_rate_dps * 60.0f,
		      ATT_SOURCES[a->source < 3 ? a->source : 0], a->stationary ? "true" : "false", a->gyro_bias_dps,
		      (unsigned long long)a->t_us);
	if (n < (int)sizeof(att))
		send_watchers(att, (size_t)n);
}

void gpsd_feed(const uint8_t *frame, size_t len)
{
	/* A5 5A | len | type | seq | puck_ubx_hdr_t | UBX payload | crc */
	if (lock && frame[4] == PUCK_MSG_ATT && len >= 6 + sizeof(puck_att_t) + 2) {
		puck_att_t a;
		memcpy(&a, frame + 6, sizeof(a));
		on_att(&a);
		return;
	}
	const size_t hdr = 6 + sizeof(puck_ubx_hdr_t);
	if (!lock || len < hdr + 2 || frame[4] != PUCK_MSG_UBX)
		return;
	const puck_ubx_hdr_t *u = (const void *)(frame + 6);
	const uint8_t *b = frame + hdr;
	size_t blen = len - hdr - 2;
	if (u->cls == 0x01 && u->id == 0x07 && blen >= 78)
		on_nav_pvt(b);
	else if (u->cls == 0x01 && u->id == 0x35 && blen >= 8)
		on_nav_sat(b, blen);
}

/* --- clients ------------------------------------------------------------ */

static const char VERSION[] =
	"{\"class\":\"VERSION\",\"release\":\"3.25\",\"rev\":\"puck\",\"proto_major\":3,\"proto_minor\":15}\r\n";
static const char DEVICES[] = "{\"class\":\"DEVICES\",\"devices\":[{\"class\":\"DEVICE\",\"path\":\"" DEVICE
			      "\",\"driver\":\"u-blox\",\"subtype\":\"SAM-M10Q\",\"activated\":\"1\",\"flags\":1,"
			      "\"native\":1,\"bps\":230400,\"cycle\":0.10}]}\r\n";

static void command_locked(int i, const char *cmd)
{
	if (!strncmp(cmd, "?WATCH", 6)) {
		int enable = strstr(cmd, "\"enable\":false") == NULL;
		clients[i].watch = enable;
		char reply[96];
		int n = snprintf(reply, sizeof(reply), "{\"class\":\"WATCH\",\"enable\":%s,\"json\":true}\r\n",
				 enable ? "true" : "false");
		if (enable)
			send_locked(i, DEVICES, sizeof(DEVICES) - 1);
		send_locked(i, reply, (size_t)n);
	} else if (!strncmp(cmd, "?POLL", 5)) {
		char reply[sizeof(last_tpv) + 96];
		size_t tl = strlen(last_tpv);
		int n = snprintf(reply, sizeof(reply), "{\"class\":\"POLL\",\"active\":%d,\"tpv\":[%.*s],\"sky\":[]}\r\n",
				 tl ? 1 : 0, tl > 2 ? (int)tl - 2 : 0, last_tpv);
		send_locked(i, reply, (size_t)n);
	} else if (!strncmp(cmd, "?DEVICES", 8)) {
		send_locked(i, DEVICES, sizeof(DEVICES) - 1);
	} else if (!strncmp(cmd, "?VERSION", 8)) {
		send_locked(i, VERSION, sizeof(VERSION) - 1);
	}
}

/* Commands end with ';' or a newline */
static void input_locked(int i, const char *data, int len)
{
	for (int k = 0; k < len; k++) {
		char c = data[k];
		if (c == ';' || c == '\n' || c == '\r') {
			clients[i].line[clients[i].line_len] = 0;
			if (clients[i].line_len)
				command_locked(i, clients[i].line);
			clients[i].line_len = 0;
			if (clients[i].fd < 0)
				return;
		} else if (clients[i].line_len < sizeof(clients[i].line) - 1) {
			clients[i].line[clients[i].line_len++] = c;
		}
	}
}

static void server_task(void *arg)
{
	int listener = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
	int yes = 1;
	setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
	struct sockaddr_in addr = {
		.sin_family = AF_INET,
		.sin_port = htons(GPSD_PORT),
		.sin_addr.s_addr = htonl(INADDR_ANY),
	};
	if (bind(listener, (struct sockaddr *)&addr, sizeof(addr)) || listen(listener, 2)) {
		ESP_LOGE(TAG, "cannot listen on %d", GPSD_PORT);
		vTaskDelete(NULL);
	}
	ESP_LOGI(TAG, "listening on %d", GPSD_PORT);

	for (;;) {
		fd_set rd;
		FD_ZERO(&rd);
		FD_SET(listener, &rd);
		int maxfd = listener;
		xSemaphoreTake(lock, portMAX_DELAY);
		for (int i = 0; i < GPSD_MAX_CLIENTS; i++) {
			if (clients[i].fd >= 0) {
				FD_SET(clients[i].fd, &rd);
				if (clients[i].fd > maxfd)
					maxfd = clients[i].fd;
			}
		}
		xSemaphoreGive(lock);

		struct timeval tv = {.tv_sec = 1};
		if (select(maxfd + 1, &rd, NULL, NULL, &tv) <= 0)
			continue;

		if (FD_ISSET(listener, &rd)) {
			int fd = accept(listener, NULL, NULL);
			if (fd >= 0) {
				int nodelay = 1;
				setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
				xSemaphoreTake(lock, portMAX_DELAY);
				int slot = -1;
				for (int i = 0; i < GPSD_MAX_CLIENTS && slot < 0; i++)
					if (clients[i].fd < 0)
						slot = i;
				if (slot < 0) {
					close(fd);
				} else {
					clients[slot].fd = fd;
					send_locked(slot, VERSION, sizeof(VERSION) - 1);
				}
				xSemaphoreGive(lock);
			}
		}

		xSemaphoreTake(lock, portMAX_DELAY);
		for (int i = 0; i < GPSD_MAX_CLIENTS; i++) {
			if (clients[i].fd < 0 || !FD_ISSET(clients[i].fd, &rd))
				continue;
			char buf[128];
			int n = recv(clients[i].fd, buf, sizeof(buf), MSG_DONTWAIT);
			if (n <= 0)
				close_client_locked(i);
			else
				input_locked(i, buf, n);
		}
		xSemaphoreGive(lock);
	}
}

void gpsd_init(void)
{
	for (int i = 0; i < GPSD_MAX_CLIENTS; i++)
		clients[i].fd = -1;
	lock = xSemaphoreCreateMutex();
	xTaskCreate(server_task, "gpsd", 4096, NULL, 6, NULL);
}

uint8_t gpsd_clients(void)
{
	uint8_t n = 0;
	for (int i = 0; i < GPSD_MAX_CLIENTS; i++)
		n += clients[i].fd >= 0;
	return n;
}

uint32_t gpsd_drops(void)
{
	return drops;
}
