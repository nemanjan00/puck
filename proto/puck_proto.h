/*
 * Puck wire protocol, shared by the STM32 firmware, the ESP32-C3 firmware
 * and the host tools.
 *
 * Frame:  A5 5A | len:u16 | type:u8 | seq:u8 | payload[len] | crc:u16
 *
 * - All multi-byte fields are little endian.
 * - crc is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over len..payload.
 * - Transports carry whole frames back to back (UDP datagrams are batched).
 *
 * Type ranges decide who handles a frame:
 *   0x00-0x3F  STM32 -> host   (sensor data, replies)
 *   0x40-0x7F  C3    -> host   (C3 status, replies)
 *   0x80-0xBF  host  -> STM32  (commands)
 *   0xC0-0xFF  host  -> C3     (commands)
 */
#pragma once

#include <stdint.h>
#include <stddef.h>

#define PUCK_SYNC0 0xA5
#define PUCK_SYNC1 0x5A
#define PUCK_HDR_LEN 6
#define PUCK_CRC_LEN 2
#define PUCK_MAX_PAYLOAD 1024
#define PUCK_MAX_FRAME (PUCK_HDR_LEN + PUCK_MAX_PAYLOAD + PUCK_CRC_LEN)

#define PUCK_UDP_PORT 4210
#define PUCK_LINK_BAUD 1000000 /* STM32 UART4 <-> C3 */

/* ---- STM32 -> host ---- */
#define PUCK_MSG_IMU 0x01
#define PUCK_MSG_UBX 0x02
#define PUCK_MSG_PPS 0x03
#define PUCK_MSG_STATUS 0x04
#define PUCK_MSG_TIMESYNC 0x05
#define PUCK_MSG_LOG 0x06
#define PUCK_MSG_ACK 0x07
#define PUCK_MSG_BARO 0x08
#define PUCK_MSG_MAG 0x09
#define PUCK_MSG_ATT 0x0A

/* ---- C3 -> host ---- */
#define PUCK_MSG_C3_STATUS 0x40
#define PUCK_MSG_C3_ACK 0x41
#define PUCK_MSG_C3_LOG 0x42
#define PUCK_MSG_C3_SCAN 0x43

/* ---- host -> STM32 ---- */
#define PUCK_CMD_TIMESYNC 0x80
#define PUCK_CMD_IMU_RATE 0x81
#define PUCK_CMD_GPS_UBX 0x82
#define PUCK_CMD_REBOOT 0x83
#define PUCK_CMD_ESP_BRIDGE 0x84
#define PUCK_CMD_ESP_EN 0x85
/* STM32 firmware update (handled by the bootloader; the application only
 * reboots into it): BEGIN {u32 size, u32 crc32}, DATA {u32 offset, bytes},
 * END. Each is ACKed; see the result codes below. */
#define PUCK_CMD_STM_BEGIN 0x86
#define PUCK_CMD_STM_DATA 0x87
#define PUCK_CMD_STM_END 0x88
#define PUCK_CMD_PROBE_C3 0x89 /* debug: which STM32 pins see the C3 (reply: LOG text) */

/* ---- host -> C3 ---- */
#define PUCK_CMD_C3_PING 0xC0
#define PUCK_CMD_C3_OTA_BEGIN 0xC1
#define PUCK_CMD_C3_OTA_DATA 0xC2
#define PUCK_CMD_C3_OTA_END 0xC3
#define PUCK_CMD_C3_REBOOT 0xC4
#define PUCK_CMD_C3_WIFI 0xC5
#define PUCK_CMD_C3_DOWNLOAD 0xC6
#define PUCK_CMD_C3_SCAN 0xC7

#define PUCK_REBOOT_NORMAL 0
#define PUCK_REBOOT_DFU 1

/* ACK results */
#define PUCK_ACK_OK 0
#define PUCK_ACK_ERROR 1
#define PUCK_ACK_REBOOTING 2 /* application: rebooting into the bootloader, send again */
#define PUCK_ACK_BAD_CRC 3
#define PUCK_ACK_BAD_SIZE 4

#pragma pack(push, 1)

/*
 * Mean of n ICM-42688P samples, in the sensor frame (not rotated to the
 * board). t_us is the data-ready time of the last sample in the window,
 * dt_us the time since the last sample of the previous window, so
 * gyro * dt is the delta angle over exactly that interval.
 */
typedef struct {
	uint64_t t_us;
	uint32_t dt_us;
	uint8_t n;
	float gyro[3];  /* rad/s */
	float accel[3]; /* m/s^2 */
	int16_t temp_cdeg;
} puck_imu_t;

/* Raw UBX message from the GNSS. t_us is when its first sync byte arrived. */
typedef struct {
	uint64_t t_us;
	uint8_t cls;
	uint8_t id;
	/* followed by the UBX payload */
} puck_ubx_hdr_t;

typedef struct {
	uint64_t t_us;
	uint32_t count;
} puck_pps_t;

#define PUCK_ST_IMU_OK (1u << 0)
#define PUCK_ST_GPS_OK (1u << 1)
#define PUCK_ST_GPS_CFG (1u << 2)
#define PUCK_ST_BRIDGE (1u << 3)
#define PUCK_ST_USB (1u << 4)
#define PUCK_ST_BARO_OK (1u << 5)
#define PUCK_ST_MAG_OK (1u << 6)

/* DPS310, t_us is when the result was read (16 Hz, 16x oversampled) */
typedef struct {
	uint64_t t_us;
	float pressure_pa;
	float temp_c;
} puck_baro_t;

/* QMC5883L on the GPS module, 50 Hz, in the chip's own axes, uncalibrated */
typedef struct {
	uint64_t t_us;
	float field_ut[3];
	uint8_t overflow; /* reading clipped at +-8 G */
} puck_mag_t;

/*
 * Vehicle heading from gyro + GNSS (20 Hz). The gyro's rate about the
 * vertical (from the accelerometer) carries the heading; GNSS course corrects
 * it while moving; the gyro bias is learned whenever the vehicle stands still.
 * The puck's rotation on the roof does not matter, only its tilt.
 */
#define PUCK_ATT_NONE 0 /* no GNSS course seen yet: heading is NAN */
#define PUCK_ATT_GNSS 1 /* corrected by GNSS course within the last 2 s */
#define PUCK_ATT_GYRO 2 /* carried by the gyro since the last GNSS course */
typedef struct {
	uint64_t t_us;
	float heading_deg;     /* true, clockwise from north, 0-360; NAN when source is NONE */
	float heading_acc_deg; /* estimated 1-sigma */
	float pitch_deg;       /* board frame: nose (the FC's arrow) up + */
	float roll_deg;        /* board frame: right side down + */
	float yaw_rate_dps;    /* heading rate, turning right + */
	float gyro_bias_dps;   /* learned bias about the vertical */
	uint8_t source;        /* PUCK_ATT_* */
	uint8_t stationary;    /* 1 while the vehicle stands still (heading frozen, bias learning) */
} puck_att_t;

typedef struct {
	uint64_t t_us;
	uint32_t flags;
	uint32_t gps_baud;
	uint32_t imu_samples;
	uint32_t imu_gaps;
	uint32_t ubx_frames;
	uint32_t ubx_errors;
	uint32_t link_rx_frames;
	uint32_t link_rx_errors;
	uint32_t tx_drops;
	uint16_t vbat_mv;
	uint16_t imu_rate_hz;
	uint8_t reset_cause; /* RCC_CSR >> 24 at boot */
	uint8_t fw_version;
	uint32_t fault_pc;   /* PC of the last HardFault, 0 if none */
	uint8_t last_checkpoint; /* main loop step running when the watchdog last fired */
} puck_status_t;

typedef struct {
	uint64_t host_t; /* echoed */
	uint64_t dev_t_us;
} puck_timesync_t;

typedef struct {
	uint8_t cmd;
	uint8_t result; /* 0 = ok */
} puck_ack_t;

typedef struct {
	uint64_t uptime_us;
	uint32_t uart_rx_frames;
	uint32_t uart_rx_errors;
	uint32_t udp_tx;
	uint32_t udp_drops;
	uint32_t udp_rx;
	int8_t rssi;
	uint8_t wifi_mode; /* 0 off, 1 AP, 2 STA */
	uint8_t clients;
	uint8_t fw_version;
	uint32_t ip; /* own address, network order */
} puck_c3_status_t;

/* OTA_BEGIN: total image size; OTA_DATA: offset + bytes; OTA_END: none. */
typedef struct {
	uint32_t size;
} puck_ota_begin_t;

typedef struct {
	uint32_t offset;
	/* followed by data */
} puck_ota_data_hdr_t;

/* WIFI: mode (1 AP, 2 STA), then NUL-terminated ssid and password. */

/*
 * C3_SCAN: count:u8, then per network
 *   rssi:i8 channel:u8 auth:u8 (wifi_auth_mode_t) ssid_len:u8 ssid[ssid_len]
 */

#pragma pack(pop)

static inline uint16_t puck_crc16(uint16_t crc, const uint8_t *p, size_t n)
{
	while (n--) {
		crc ^= (uint16_t)(*p++) << 8;
		for (int i = 0; i < 8; i++)
			crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
	}
	return crc;
}

/* Writes a full frame into out (PUCK_HDR_LEN + len + PUCK_CRC_LEN bytes). */
static inline size_t puck_encode(uint8_t *out, uint8_t type, uint8_t seq, const void *payload, uint16_t len)
{
	out[0] = PUCK_SYNC0;
	out[1] = PUCK_SYNC1;
	out[2] = (uint8_t)len;
	out[3] = (uint8_t)(len >> 8);
	out[4] = type;
	out[5] = seq;
	const uint8_t *src = (const uint8_t *)payload;
	for (uint16_t i = 0; i < len; i++)
		out[PUCK_HDR_LEN + i] = src[i];
	uint16_t crc = puck_crc16(0xFFFF, out + 2, (size_t)len + 4);
	out[PUCK_HDR_LEN + len] = (uint8_t)crc;
	out[PUCK_HDR_LEN + len + 1] = (uint8_t)(crc >> 8);
	return (size_t)PUCK_HDR_LEN + len + PUCK_CRC_LEN;
}

/* Byte-at-a-time decoder. */
typedef struct {
	uint8_t buf[PUCK_MAX_FRAME];
	uint16_t pos;
	uint16_t len;
	uint32_t frames;
	uint32_t errors;
} puck_parser_t;

/*
 * Feed one byte. Returns the total frame length once a complete frame with a
 * valid CRC sits in p->buf, otherwise 0.
 */
static inline size_t puck_parse(puck_parser_t *p, uint8_t b)
{
	if (p->pos == 0) {
		if (b == PUCK_SYNC0)
			p->buf[p->pos++] = b;
		return 0;
	}
	if (p->pos == 1) {
		if (b == PUCK_SYNC1) {
			p->buf[p->pos++] = b;
		} else {
			p->pos = (b == PUCK_SYNC0) ? 1 : 0;
		}
		return 0;
	}
	p->buf[p->pos++] = b;
	if (p->pos == 4) {
		p->len = (uint16_t)(p->buf[2] | (p->buf[3] << 8));
		if (p->len > PUCK_MAX_PAYLOAD) {
			p->errors++;
			p->pos = 0;
		}
		return 0;
	}
	if (p->pos < PUCK_HDR_LEN + p->len + PUCK_CRC_LEN)
		return 0;

	size_t total = p->pos;
	p->pos = 0;
	uint16_t crc = puck_crc16(0xFFFF, p->buf + 2, (size_t)p->len + 4);
	uint16_t got = (uint16_t)(p->buf[total - 2] | (p->buf[total - 1] << 8));
	if (crc != got) {
		p->errors++;
		return 0;
	}
	p->frames++;
	return total;
}
