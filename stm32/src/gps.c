#include "gps.h"

#include "clock.h"
#include "uart.h"

#define UBX_SYNC1 0xB5
#define UBX_SYNC2 0x62
#define UBX_MAX_PAYLOAD 1000

#define CLS_ACK 0x05
#define CLS_CFG 0x06
#define CLS_MON 0x0A
#define ID_VALSET 0x8A
#define ID_MON_VER 0x04

/* u-blox M10 configuration keys (RAM layer only: MAX-M10S has no flash) */
#define CFG_UART1_BAUDRATE 0x40520001
#define CFG_UART1INPROT_NMEA 0x10730002
#define CFG_UART1OUTPROT_UBX 0x10740001
#define CFG_UART1OUTPROT_NMEA 0x10740002
#define CFG_MSGOUT_UBX_NAV_PVT_UART1 0x20910007
#define CFG_MSGOUT_UBX_NAV_SAT_UART1 0x20910016
#define CFG_RATE_MEAS 0x30210001
#define CFG_RATE_NAV 0x30210002
#define CFG_NAVSPG_DYNMODEL 0x20110021
#define CFG_SIGNAL_GPS_ENA 0x1031001f
#define CFG_SIGNAL_SBAS_ENA 0x10310020
#define CFG_SIGNAL_GAL_ENA 0x10310021
#define CFG_SIGNAL_BDS_ENA 0x10310022
#define CFG_SIGNAL_QZSS_ENA 0x10310024
#define CFG_SIGNAL_GLO_ENA 0x10310025

#define DYNMODEL_AUTOMOTIVE 4

/* Matek M10Q-5883 ships at 9600, most other M10 boards at 38400 or 115200 */
static const uint32_t probe_bauds[] = {9600, 38400, 115200, 230400, 57600, 460800};
#define N_PROBE (sizeof(probe_bauds) / sizeof(probe_bauds[0]))

typedef enum {
	ST_PROBE_SEND,
	ST_PROBE_WAIT,
	ST_CFG_SIGNALS,
	ST_CFG_SIGNALS_WAIT,
	ST_CFG_MAIN,
	ST_CFG_MAIN_WAIT,
	ST_RUN,
} state_t;

static gps_frame_cb frame_cb;
static state_t state;
static uint32_t probe_idx;
static uint32_t deadline;
static uint32_t cur_baud;
static int configured;
static volatile int ack_state; /* 0 pending, 1 ack, -1 nak */
static uint32_t last_frame_t;
static int have_frame;
static uint32_t frames, errors;

/* Parser */
static enum { P_SYNC1, P_SYNC2, P_CLS, P_ID, P_LEN1, P_LEN2, P_PAYLOAD, P_CKA, P_CKB } pstate;
static uint8_t p_cls, p_id, ck_a, ck_b;
static uint16_t p_len, p_pos;
static uint8_t p_buf[UBX_MAX_PAYLOAD];
static uint32_t p_t;

static int deadline_passed(void)
{
	return (int32_t)(time_us32() - deadline) >= 0;
}

static void set_deadline(uint32_t ms)
{
	deadline = time_us32() + ms * 1000;
}

static void send_ubx(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len)
{
	uint8_t hdr[6] = {UBX_SYNC1, UBX_SYNC2, cls, id, (uint8_t)len, (uint8_t)(len >> 8)};
	uint8_t a = 0, b = 0;
	for (int i = 2; i < 6; i++) {
		a += hdr[i];
		b += a;
	}
	for (uint16_t i = 0; i < len; i++) {
		a += payload[i];
		b += a;
	}
	uint8_t ck[2] = {a, b};
	uart_write(UART_GPS, hdr, sizeof(hdr));
	uart_write(UART_GPS, payload, len);
	uart_write(UART_GPS, ck, sizeof(ck));
}

/* VALSET builder */
static uint8_t vs_buf[128];
static uint16_t vs_len;

static void vs_begin(void)
{
	vs_buf[0] = 0; /* version */
	vs_buf[1] = 1; /* RAM layer */
	vs_buf[2] = 0;
	vs_buf[3] = 0;
	vs_len = 4;
}

static void vs_add(uint32_t key, uint32_t val)
{
	static const uint8_t size_lut[8] = {0, 1, 1, 2, 4, 8, 0, 0};
	uint8_t size = size_lut[(key >> 28) & 7];
	for (int i = 0; i < 4; i++)
		vs_buf[vs_len++] = (uint8_t)(key >> (8 * i));
	for (int i = 0; i < size; i++)
		vs_buf[vs_len++] = (uint8_t)(val >> (8 * i));
}

static void vs_send(void)
{
	ack_state = 0;
	send_ubx(CLS_CFG, ID_VALSET, vs_buf, vs_len);
}

static void on_frame(void)
{
	frames++;
	have_frame = 1;
	last_frame_t = time_us32();

	if (p_cls == CLS_ACK && p_len >= 2 && p_buf[0] == CLS_CFG && p_buf[1] == ID_VALSET)
		ack_state = (p_id == 0x01) ? 1 : -1;

	if (frame_cb)
		frame_cb(time_extend(p_t), p_cls, p_id, p_buf, p_len);
}

static void parse(uint8_t c, uint32_t t)
{
	switch (pstate) {
	case P_SYNC1:
		if (c == UBX_SYNC1) {
			p_t = t;
			pstate = P_SYNC2;
		}
		return;
	case P_SYNC2:
		pstate = (c == UBX_SYNC2) ? P_CLS : (c == UBX_SYNC1 ? P_SYNC2 : P_SYNC1);
		if (c == UBX_SYNC1)
			p_t = t;
		return;
	case P_CLS:
		p_cls = c;
		ck_a = ck_b = 0;
		pstate = P_ID;
		break;
	case P_ID:
		p_id = c;
		pstate = P_LEN1;
		break;
	case P_LEN1:
		p_len = c;
		pstate = P_LEN2;
		break;
	case P_LEN2:
		p_len |= (uint16_t)c << 8;
		p_pos = 0;
		if (p_len > UBX_MAX_PAYLOAD) {
			errors++;
			pstate = P_SYNC1;
			return;
		}
		pstate = p_len ? P_PAYLOAD : P_CKA;
		break;
	case P_PAYLOAD:
		p_buf[p_pos++] = c;
		if (p_pos == p_len)
			pstate = P_CKA;
		break;
	case P_CKA:
		pstate = (c == ck_a) ? P_CKB : P_SYNC1;
		if (c != ck_a)
			errors++;
		return;
	case P_CKB:
		pstate = P_SYNC1;
		if (c == ck_b)
			on_frame();
		else
			errors++;
		return;
	}
	ck_a += c;
	ck_b += ck_a;
}

static void set_baud(uint32_t baud)
{
	cur_baud = baud;
	uart_set_baud(UART_GPS, baud);
	pstate = P_SYNC1;
}

static void start_probe(void)
{
	configured = 0;
	have_frame = 0;
	state = ST_PROBE_SEND;
}

void gps_init(gps_frame_cb cb)
{
	frame_cb = cb;
	uart_init(UART_GPS, probe_bauds[0]);
	cur_baud = probe_bauds[0];
	probe_idx = 0;
	/* Give the receiver time to boot alongside us */
	set_deadline(300);
	start_probe();
}

void gps_poll(void)
{
	uint8_t c;
	uint32_t t;
	while (uart_read(UART_GPS, &c, &t))
		parse(c, t);

	switch (state) {
	case ST_PROBE_SEND:
		if (!deadline_passed())
			break;
		/* Tell the receiver, at its current guessed baud, to move to ours */
		set_baud(probe_bauds[probe_idx]);
		vs_begin();
		vs_add(CFG_UART1_BAUDRATE, GPS_BAUD);
		vs_send();
		while (!uart_tx_idle(UART_GPS))
			;
		delay_ms(20);
		set_baud(GPS_BAUD);
		have_frame = 0;
		send_ubx(CLS_MON, ID_MON_VER, 0, 0);
		set_deadline(400);
		state = ST_PROBE_WAIT;
		break;

	case ST_PROBE_WAIT:
		if (have_frame) {
			state = ST_CFG_SIGNALS;
		} else if (deadline_passed()) {
			probe_idx = (probe_idx + 1) % N_PROBE;
			set_deadline(probe_idx == 0 ? 2000 : 0);
			state = ST_PROBE_SEND;
		}
		break;

	case ST_CFG_SIGNALS:
		/* GPS + Galileo (+SBAS, QZSS) is what allows 10 Hz on the M10 */
		vs_begin();
		vs_add(CFG_SIGNAL_GPS_ENA, 1);
		vs_add(CFG_SIGNAL_SBAS_ENA, 1);
		vs_add(CFG_SIGNAL_GAL_ENA, 1);
		vs_add(CFG_SIGNAL_QZSS_ENA, 1);
		vs_add(CFG_SIGNAL_BDS_ENA, 0);
		vs_add(CFG_SIGNAL_GLO_ENA, 0);
		vs_send();
		set_deadline(1000);
		state = ST_CFG_SIGNALS_WAIT;
		break;

	case ST_CFG_SIGNALS_WAIT:
		/* A signal change restarts the GNSS core; let it settle before continuing */
		if (deadline_passed())
			state = ST_CFG_MAIN;
		break;

	case ST_CFG_MAIN:
		vs_begin();
		vs_add(CFG_UART1INPROT_NMEA, 0);
		vs_add(CFG_UART1OUTPROT_UBX, 1);
		vs_add(CFG_UART1OUTPROT_NMEA, 0);
		vs_add(CFG_MSGOUT_UBX_NAV_PVT_UART1, 1);
		vs_add(CFG_MSGOUT_UBX_NAV_SAT_UART1, 10); /* satellite list once a second */
		vs_add(CFG_RATE_MEAS, 100);
		vs_add(CFG_RATE_NAV, 1);
		vs_add(CFG_NAVSPG_DYNMODEL, DYNMODEL_AUTOMOTIVE);
		vs_send();
		set_deadline(1000);
		state = ST_CFG_MAIN_WAIT;
		break;

	case ST_CFG_MAIN_WAIT:
		if (ack_state == 1) {
			configured = 1;
			state = ST_RUN;
		} else if (ack_state == -1 || deadline_passed()) {
			/* Still running at our baud, so keep the data flowing; retry later */
			set_deadline(5000);
			state = ST_RUN;
		}
		break;

	case ST_RUN:
		if (!configured && deadline_passed()) {
			state = ST_CFG_SIGNALS;
		} else if (time_us32() - last_frame_t > 3000000) {
			/* Receiver went quiet (power cycle?): find it again */
			probe_idx = 0;
			set_deadline(0);
			start_probe();
		}
		break;
	}
}

void gps_send_raw(const uint8_t *data, size_t len)
{
	uart_write(UART_GPS, data, len);
}

int gps_ok(void)
{
	return state == ST_RUN && time_us32() - last_frame_t < 2000000;
}

int gps_configured(void)
{
	return configured;
}

uint32_t gps_baud(void)
{
	return cur_baud;
}

uint32_t gps_frames(void)
{
	return frames;
}

uint32_t gps_errors(void)
{
	return errors;
}
