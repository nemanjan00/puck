/*
 * Connection to the puck: WebSocket carrying binary puck frames, decoded and
 * written into the store. Also runs time sync against the device clock.
 */
const qrp = require("@nemanjan00/qrp");
const socket = require("@nemanjan00/qrp/socket").socket;
const poll = require("@nemanjan00/qrp/browser").poll;
const assign = require("@nemanjan00/qrp/store").assign;

const protocol = require("../../utils/protocol");
const messages = require("../../utils/messages");
const store = require("../store");
const series = require("../series");

const WS_PATH = "/ws";
const TIMESYNC_MS = 500;
const PLOT_MS = 100;
const RATE_MS = 1000;
/* Keep this many time sync samples; the lowest-RTT one gives the offset */
const TIMESYNC_WINDOW = 20;
/* A PPS edge this close before a top-of-second NAV-PVT marks that second */
const PPS_MATCH_US = 300000;

const hostMicros = () => {
	return (performance.timeOrigin + performance.now()) * 1000;
};

const createLink = () => {
	const parser = protocol.createParser();
	const syncSamples = [];
	let frameCount = 0;
	let imuLatest = null;
	let syncOffset = null;
	let lastPps = null;

	const ws = socket(WS_PATH, {
		binaryType: "arraybuffer",
		decode: (data) => {
			return { type: "frames", data: data };
		}
	});

	const onTimesync = (message) => {
		const now = hostMicros();
		const rtt = now - message.host;
		syncSamples.push({ rtt: rtt, offset: message.device - (message.host + rtt / 2) });
		if(syncSamples.length > TIMESYNC_WINDOW) {
			syncSamples.shift();
		}
		const best = syncSamples.reduce((a, b) => {
			if(b.rtt < a.rtt) {
				return b;
			}
			return a;
		});
		syncOffset = best.offset;
		assign(store.timesync, {
			offsetMs: best.offset / 1000,
			rttMs: rtt / 1000,
			bestRttMs: best.rtt / 1000,
			jitterMs: Math.abs(syncSamples[syncSamples.length - 1].offset - best.offset) / 1000
		});
	};

	/*
	 * Device clock -> UTC from GNSS: the PPS edge when there is one (exact),
	 * otherwise NAV-PVT arrival (late by the receiver's output latency).
	 * Through the time sync offset this tells how far the laptop clock is off.
	 */
	const onGpsTime = (message) => {
		const pvt = message.pvt;
		if(!pvt.validTime || syncOffset === null) {
			return;
		}
		const utcMicros = pvt.time.getTime() * 1000 + pvt.nano / 1000;
		const anchor = (() => {
			const topOfSecond = Math.abs(pvt.nano) < 50e6;
			if(lastPps && topOfSecond && message.t - lastPps.t < PPS_MATCH_US && message.t > lastPps.t) {
				return { source: "PPS", device: lastPps.t, utc: Math.round(utcMicros / 1e6) * 1e6 };
			}
			return { source: "NAV-PVT arrival", device: message.t, utc: utcMicros };
		})();
		const laptopAtAnchor = anchor.device - syncOffset;
		assign(store.gpsTime, {
			source: anchor.source,
			laptopErrorMs: (laptopAtAnchor - anchor.utc) / 1000
		});
	};

	const handlers = {
		imu: (message) => {
			imuLatest = message;
			series.addImu(message);
		},
		baro: (message) => {
			store.baro = message;
			series.addPressure(message.pressure);
		},
		mag: (message) => {
			store.mag = message;
		},
		att: (message) => {
			store.att = message;
			store.attTime = Date.now();
		},
		ubx: (message) => {
			if(message.pvt) {
				store.pvt = message.pvt;
				store.pvtTime = Date.now();
				onGpsTime(message);
			}
			if(message.sky) {
				store.sky = Object.freeze(message.sky);
				store.skyTime = Date.now();
			}
			if(message.version) {
				store.gnssVersion = message.version;
			}
		},
		pps: (message) => {
			lastPps = message;
			store.pps = message;
		},
		status: (message) => {
			store.status = message;
		},
		c3status: (message) => {
			store.c3 = message;
		},
		timesync: onTimesync,
		scan: (message) => {
			assign(store.wifi, { scanning: false, networks: message.networks });
		},
		ack: (message) => {
			store.lastAck = "STM32 0x" + message.command.toString(16) + (message.ok ? " ok" : " failed");
		},
		c3ack: (message) => {
			store.lastAck = "C3 0x" + message.command.toString(16) + (message.ok ? " ok" : " failed");
		}
	};

	ws.on("frames", (message) => {
		qrp.batch(() => {
			parser.feed(new Uint8Array(message.data)).forEach((frame) => {
				frameCount++;
				const decoded = messages.decode(frame);
				const handler = handlers[decoded.kind];
				if(handler) {
					handler(decoded);
				}
			});
		});
	});

	qrp.effect(() => {
		store.connection.state = ws.status.state;
	});

	poll(() => {
		ws.send(messages.timesync(hostMicros()));
	}, TIMESYNC_MS);

	// IMU and plots are pushed to the views at a fixed, low rate
	poll(() => {
		qrp.batch(() => {
			store.plots = series.snapshot();
			if(imuLatest) {
				store.imu = imuLatest;
				store.imuTime = Date.now();
			}
		});
	}, PLOT_MS);

	poll(() => {
		assign(store.connection, { framesPerSecond: frameCount, crcErrors: parser.errors });
		store.now = Date.now();
		frameCount = 0;
	}, RATE_MS);

	return {
		send: (frame) => {
			return ws.send(frame);
		},
		status: ws.status
	};
};

module.exports = {
	createLink: createLink
};
