/*
 * The dash: big live tiles across the top, instrument-style.
 */
const el = require("@nemanjan00/qrp").el;
const list = require("@nemanjan00/qrp").list;

const store = require("../../store");
const attitude = require("../../../utils/attitude");
const widgets = require("../widgets");
const fixed = widgets.fixed;

const GNSS_STALE_MS = 2000;
const ATT_STALE_MS = 2000;
const ATT_SOURCE_NAMES = { gnss: "gyro + GNSS", gyro: "gyro only" };
const DEG = 180 / Math.PI;
const COMPASS_TICKS = Array.from({ length: 36 }).map((_, i) => i * 10);
const CARDINALS = [["N", 0], ["E", 90], ["S", 180], ["W", 270]];

const gnssFresh = () => {
	return Boolean(store.pvt) && store.now - store.pvtTime < GNSS_STALE_MS;
};

const hasFix = () => {
	return gnssFresh() && store.pvt.fixType >= 3 && store.pvt.fixOk;
};

/* Roll and pitch from the accelerometer alone: fine parked, biased while accelerating */
const tilt = () => {
	if(!store.imu) {
		return null;
	}
	return attitude.tilt(attitude.toBoard(store.imu.accel));
};

/**
 * @param {Object} options
 * @param {string} options.label
 * @param {function(): string} options.value big number
 * @param {function(): string} [options.unit]
 * @param {function(): string} [options.sub] small line under the value
 * @param {function(): string} [options.tone] "ok" | "warn" | "bad" | ""
 */
const tile = (options) => {
	return el("div", { class: () => "tile " + (options.tone ? options.tone() : "") },
		el("div", { class: "tile-label" }, options.label),
		el("div", { class: "tile-value" },
			options.value,
			el("span", { class: "tile-unit" }, options.unit || "")),
		el("div", { class: "tile-sub" }, options.sub || ""));
};

/*
 * Vehicle heading: the puck's gyro + GNSS heading when it has one, else the
 * GNSS course; null without either.
 */
const vehicleHeading = () => {
	const att = store.att;
	if(att && att.heading !== null && store.now - store.attTime < ATT_STALE_MS) {
		const parked = att.stationary ? ", parked" : "";
		return {
			value: att.heading,
			sub: "± " + fixed(att.headingAcc, 1, "°") + " · " + ATT_SOURCE_NAMES[att.source] + parked
		};
	}
	if(hasFix()) {
		return { value: store.pvt.heading, sub: "± " + fixed(store.pvt.headAcc, 1, "°") + " · GNSS course" };
	}
	return null;
};

const compass = () => {
	const heading = () => (vehicleHeading() ? vehicleHeading().value : 0);
	return el("div", { class: () => "tile instrument " + (vehicleHeading() ? "" : "dim") },
		el("div", { class: "tile-label" }, "Heading"),
		el("svg", { viewBox: "-60 -60 120 120", class: "dial" },
			el("g", { transform: () => "rotate(" + (-heading()) + ")" },
				el("circle", { r: 54, class: "dial-ring" }),
				list(() => COMPASS_TICKS, (deg) => deg, (deg) => {
					const long = deg % 90 === 0;
					return el("line", {
						x1: 0, y1: -54, x2: 0, y2: long ? -44 : -49,
						class: "dial-tick",
						transform: "rotate(" + deg + ")"
					});
				}),
				list(() => CARDINALS, (c) => c[0], (c) => {
					return el("text", {
						class: c[0] === "N" ? "dial-text north" : "dial-text",
						transform: "rotate(" + c[1] + ") translate(0 -32) rotate(" + (-c[1]) + ")"
					}, c[0]);
				})),
			el("path", { d: "M0 -50 L7 -36 L-7 -36 Z", class: "dial-pointer" }),
			el("text", { class: "dial-readout", y: 8 }, () => (vehicleHeading() ? fixed(heading(), 0) + "°" : "—"))),
		el("div", { class: "tile-sub" }, () => {
			if(!vehicleHeading()) {
				return "needs a fix and a first drive";
			}
			return vehicleHeading().sub;
		}));
};

const horizon = () => {
	const roll = () => (tilt() ? tilt().roll : 0);
	const pitch = () => (tilt() ? tilt().pitch : 0);
	return el("div", { class: "tile instrument" },
		el("div", { class: "tile-label" }, "Attitude: nose up +, right +"),
		el("svg", { viewBox: "-60 -60 120 120", class: "dial" },
			el("defs", {}, el("clipPath", { id: "horizon-clip" }, el("circle", { r: 54 }))),
			el("g", { "clip-path": "url(#horizon-clip)" },
				el("g", { transform: () => "rotate(" + (-roll()) + ") translate(0 " + (pitch() * 1.5) + ")" },
					el("rect", { x: -120, y: -120, width: 240, height: 120, class: "sky" }),
					el("rect", { x: -120, y: 0, width: 240, height: 120, class: "ground" }),
					el("line", { x1: -120, y1: 0, x2: 120, y2: 0, class: "horizon-line" }))),
			el("circle", { r: 54, class: "dial-ring" }),
			el("path", { d: "M-30 0 H-10 L0 8 L10 0 H30", class: "aircraft" })),
		el("div", { class: "tile-sub" }, () => "pitch " + widgets.signed(tilt() && tilt().pitch, 1, 2) + "°"),
		el("div", { class: "tile-sub" }, () => "roll\u2007" + widgets.signed(tilt() && tilt().roll, 1, 3) + "°"));
};

const telemetry = () => {
	return el("div", { class: "tiles" },
		tile({
			label: "Speed",
			value: () => (gnssFresh() ? fixed(store.pvt.speed * 3.6, 1) : "—"),
			unit: "km/h",
			sub: () => (gnssFresh() ? "± " + fixed(store.pvt.sAcc * 3.6, 1, "km/h") : "no GNSS")
		}),
		compass(),
		horizon(),
		tile({
			label: "GNSS",
			value: () => (gnssFresh() ? String(store.pvt.numSV) : "—"),
			unit: "sats",
			sub: () => (gnssFresh() ? store.pvt.fix : "no data"),
			tone: () => {
				if(hasFix()) {
					return "ok";
				}
				if(gnssFresh()) {
					return "warn";
				}
				return "bad";
			}
		}),
		tile({
			label: "Position accuracy",
			value: () => (gnssFresh() ? fixed(store.pvt.hAcc, 1) : "—"),
			unit: "m",
			sub: () => (gnssFresh() ? fixed(store.pvt.lat, 6) + ", " + fixed(store.pvt.lon, 6) : "")
		}),
		tile({
			label: "Yaw rate (left +)",
			value: () => (store.imu ? widgets.signed(attitude.toBoard(store.imu.gyro)[2] * DEG, 1, 2) : "—"),
			unit: "°/s",
			sub: () => (store.imu ? fixed(Math.hypot(...store.imu.accel) / 9.80665, 3, "g") : "")
		}),
		tile({
			label: "Altitude",
			value: () => {
				if(gnssFresh()) {
					return fixed(store.pvt.heightMsl, 1);
				}
				if(store.baro) {
					return fixed(44330 * (1 - Math.pow(store.baro.pressure / 101325, 0.1903)), 1);
				}
				return "—";
			},
			unit: "m",
			sub: () => (gnssFresh() ? "GNSS MSL" : "barometric (ISA)")
		}),
		tile({
			label: "Battery",
			value: () => {
				if(!store.status || store.status.vbat < 1) {
					return "USB";
				}
				return fixed(store.status.vbat, 2);
			},
			unit: () => (store.status && store.status.vbat >= 1 ? "V" : ""),
			sub: () => (store.baro ? fixed(store.baro.temp, 1, "°C board") : "")
		}),
		tile({
			label: "Link",
			value: () => String(store.connection.framesPerSecond),
			unit: "fr/s",
			sub: () => "rtt " + fixed(store.timesync.bestRttMs, 1, "ms"),
			tone: () => (store.connection.state === "open" ? "ok" : "bad")
		}));
};

module.exports = telemetry;
