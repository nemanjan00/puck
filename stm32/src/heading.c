/*
 * Vehicle heading: gyro + GNSS course, with gyro bias learned at standstill.
 *
 * - The accelerometer gives "up" in board axes, slowly (UP_TAU_S) and only
 *   while nothing but gravity acts on it, since centripetal acceleration in
 *   turns would tilt it; the gyro's component along it is the turn rate,
 *   whatever way the puck is rotated on the roof.
 * - Moving above HEADING_GNSS_MIN_SPEED with a usable headAcc, GNSS course
 *   (NAV-PVT headMot) pulls the heading in, faster the better headAcc is.
 * - Standing still (GNSS speed ~0 and a quiet IMU for STILL_HOLD_S): the
 *   heading is frozen and the turn rate seen is taken as gyro bias.
 */
#include "heading.h"

#include <math.h>
#include <string.h>

#define DEG (180.0f / 3.14159265f)

#define HEADING_GNSS_MIN_SPEED 2.0f  /* m/s: below this GNSS course is noise */
#define HEADING_GNSS_MAX_ACC 15.0f   /* deg: ignore worse headAcc */
#define HEADING_GNSS_TAU_S 2.0f      /* correction time constant at headAcc 5 deg */
#define HEADING_GNSS_FRESH_US 2000000
#define STILL_SPEED 0.25f            /* m/s */
#define STILL_GYRO 0.035f            /* rad/s, low-passed gyro magnitude (2 deg/s) */
#define STILL_ACCEL 0.15f            /* m/s^2, low-passed deviation of |a| */
#define STILL_HOLD_S 1.0f
#define BIAS_TAU_S 20.0f
#define BIAS_MAX 0.03f               /* rad/s; a "bias" above this is a slow turn, not bias */
#define DRIFT_DPS 0.02f              /* heading uncertainty growth on gyro alone */
#define UP_TAU_S 10.0f               /* the puck is fixed to the car: "up" changes only with road slope */
#define UP_QUIET_ACCEL 0.4f          /* m/s^2: update "up" only without centripetal/linear acceleration */
#define UP_QUIET_GYRO 0.05f          /* rad/s */
#define MOVE_RATE 0.05f              /* rad/s: a turn this fast ends "standing still" at once */
#define NOISE_TAU_S 0.3f
#define PVT_SPEED_VALID_US 1500000

static float up[3];
static int have_up;
static float heading = NAN;
static float heading_acc = NAN;
static float bias;          /* rad/s about up, counter-clockwise + */
static float rate;          /* rad/s, heading rate, right + */
static float gyro_lp, accel_mag_lp, accel_dev_lp;
static float still_s;
static uint64_t last_t;
static uint64_t last_gnss_us;
static uint64_t pvt_t_us;
static float pvt_speed = -1.0f;

static float wrap360(float a)
{
	a = fmodf(a, 360.0f);
	return a < 0.0f ? a + 360.0f : a;
}

static float wrap180(float a)
{
	a = wrap360(a);
	return a > 180.0f ? a - 360.0f : a;
}

void heading_imu(const puck_imu_t *s)
{
	/* Sensor to board axes (forward, left, up), as in web/src/utils/attitude */
	const float g[3] = {-s->gyro[1], s->gyro[0], s->gyro[2]};
	const float a[3] = {-s->accel[1], s->accel[0], s->accel[2]};
	float dt = s->dt_us * 1e-6f;
	if (dt <= 0.0f || dt > 0.1f)
		dt = 0.005f;
	last_t = s->t_us;

	const float amag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
	const float gmag = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
	if (!have_up) {
		memcpy(up, a, sizeof(up));
		accel_mag_lp = amag;
		have_up = 1;
	}
	const float kn = dt / NOISE_TAU_S;
	if (fabsf(amag - 9.80665f) < UP_QUIET_ACCEL && gmag < UP_QUIET_GYRO) {
		/* settle fast after boot, then follow slowly */
		const float ku = dt / (last_t < 5000000 ? 0.5f : UP_TAU_S);
		for (int i = 0; i < 3; i++)
			up[i] += (a[i] - up[i]) * ku;
	}
	accel_mag_lp += (amag - accel_mag_lp) * kn;
	accel_dev_lp += (fabsf(amag - accel_mag_lp) - accel_dev_lp) * kn;
	gyro_lp += (gmag - gyro_lp) * kn;

	const float n = sqrtf(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
	if (n < 1.0f)
		return;
	const float w_up = (g[0] * up[0] + g[1] * up[1] + g[2] * up[2]) / n;

	/* Standing still: quiet IMU, and GNSS (when it has a fresh speed) agrees */
	int gnss_still = pvt_speed < 0.0f || s->t_us - pvt_t_us > PVT_SPEED_VALID_US || pvt_speed < STILL_SPEED;
	int quiet = gyro_lp < STILL_GYRO && accel_dev_lp < STILL_ACCEL;
	int turning = fabsf(w_up - bias) > MOVE_RATE;
	still_s = (gnss_still && quiet && !turning) ? still_s + dt : 0.0f;

	if (still_s >= STILL_HOLD_S) {
		if (fabsf(w_up) < BIAS_MAX)
			bias += (w_up - bias) * (dt / BIAS_TAU_S);
		rate = 0.0f;
		return; /* a parked car does not turn */
	}

	/* Counter-clockwise about up turns the heading left */
	rate = -(w_up - bias);
	if (!isnan(heading)) {
		heading = wrap360(heading + rate * DEG * dt);
		heading_acc += DRIFT_DPS * dt;
	}
}

void heading_pvt(uint64_t t_us, const uint8_t *b, uint16_t len)
{
	if (len < 78)
		return;
	int32_t head_mot, gspeed;
	uint32_t head_acc;
	memcpy(&gspeed, b + 60, 4);
	memcpy(&head_mot, b + 64, 4);
	memcpy(&head_acc, b + 72, 4);
	const int fix_ok = (b[21] & 0x01) && (b[20] == 2 || b[20] == 3 || b[20] == 4);
	if (!fix_ok) {
		pvt_speed = -1.0f;
		return;
	}
	pvt_speed = gspeed * 1e-3f;
	pvt_t_us = t_us;

	const float course = head_mot * 1e-5f;
	const float acc = head_acc * 1e-5f;
	if (pvt_speed < HEADING_GNSS_MIN_SPEED || acc > HEADING_GNSS_MAX_ACC)
		return;

	if (isnan(heading)) {
		heading = wrap360(course);
		heading_acc = acc;
	} else {
		/* 10 Hz updates; worse headAcc, slower pull */
		float k = 0.1f / (HEADING_GNSS_TAU_S * fmaxf(1.0f, acc / 5.0f));
		heading = wrap360(heading + k * wrap180(course - heading));
		heading_acc += (acc - heading_acc) * k * 4.0f;
		if (heading_acc > acc * 3.0f)
			heading_acc = acc * 3.0f;
	}
	last_gnss_us = t_us;
}

void heading_get(puck_att_t *o)
{
	memset(o, 0, sizeof(*o));
	o->t_us = last_t;
	o->heading_deg = heading;
	o->heading_acc_deg = heading_acc;
	if (isnan(heading))
		o->source = PUCK_ATT_NONE;
	else if (last_t - last_gnss_us < HEADING_GNSS_FRESH_US)
		o->source = PUCK_ATT_GNSS;
	else
		o->source = PUCK_ATT_GYRO;
	o->stationary = still_s >= STILL_HOLD_S;
	o->yaw_rate_dps = rate * DEG;
	o->gyro_bias_dps = bias * DEG;
	if (have_up) {
		o->pitch_deg = atan2f(up[0], sqrtf(up[1] * up[1] + up[2] * up[2])) * DEG;
		o->roll_deg = atan2f(up[1], up[2]) * DEG;
	}
}
