/*
 * Everything the dashboard shows. High-rate data (IMU) does not live here
 * sample by sample; see ../series for that.
 */
const state = require("@nemanjan00/qrp").state;

const store = state({
	connection: {
		state: "connecting",
		framesPerSecond: 0,
		crcErrors: 0
	},
	status: null,
	c3: null,
	imu: null,
	imuTime: 0,
	baro: null,
	mag: null,
	att: null,
	attTime: 0,
	pvt: null,
	sky: null,
	skyTime: 0,
	pvtTime: 0,
	gnssVersion: "",
	pps: null,
	timesync: {
		offsetMs: null,
		rttMs: null,
		bestRttMs: null,
		jitterMs: null
	},
	gpsTime: {
		source: "",
		laptopErrorMs: null
	},
	plots: Object.freeze({ gyro: [[], [], []], accel: [[], [], []], pressure: [] }),
	wifi: {
		scanning: false,
		networks: [],
		selected: "",
		password: "",
		message: ""
	},
	lastAck: "",
	now: Date.now()
});

module.exports = store;
