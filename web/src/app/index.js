/*
 * Puck dashboard. Served by the ESP32-C3 (or the laptop dev bridge) and fed
 * by binary puck frames on /ws.
 */
const el = require("@nemanjan00/qrp").el;
const mount = require("@nemanjan00/qrp").mount;

const createLink = require("./link").createLink;
const header = require("./views/header");
const telemetry = require("./views/telemetry");
const imu = require("./views/imu");
const gnss = require("./views/gnss");
const satellites = require("./views/satellites");
const sensors = require("./views/sensors");
const system = require("./views/system");
const wifi = require("./views/wifi");

mount(document.body, () => {
	const link = createLink();
	return el("main", {},
		header(),
		telemetry(),
		el("div", { class: "panels" },
			imu(),
			gnss(),
			satellites(),
			sensors(),
			system(link),
			wifi(link)));
});
