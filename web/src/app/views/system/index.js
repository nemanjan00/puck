const el = require("@nemanjan00/qrp").el;
const list = require("@nemanjan00/qrp").list;

const store = require("../../store");
const messages = require("../../../utils/messages");
const widgets = require("../widgets");
const fixed = widgets.fixed;

const IMU_RATES = [50, 100, 200, 500, 1000];

const counter = (label, read) => {
	return widgets.field(label, () => {
		if(!store.status) {
			return "—";
		}
		return String(read(store.status));
	});
};

/**
 * @param {Object} link from ../../link, used to send commands
 */
const system = (link) => {
	return widgets.panel("System",
		el("div", { class: "flags" },
			widgets.flag("IMU", () => Boolean(store.status && store.status.flags.imu)),
			widgets.flag("Baro", () => Boolean(store.status && store.status.flags.baro)),
			widgets.flag("GNSS", () => Boolean(store.status && store.status.flags.gps)),
			widgets.flag("GNSS cfg", () => Boolean(store.status && store.status.flags.gpsConfigured)),
			widgets.flag("Compass", () => Boolean(store.status && store.status.flags.mag)),
			widgets.flag("C3", () => Boolean(store.c3))),
		el("h3", {}, "STM32"),
		counter("Uptime", (s) => fixed(s.t / 1e6, 0, "s")),
		counter("Firmware", (s) => s.firmware),
		counter("IMU samples / gaps", (s) => s.imuSamples + " / " + s.imuGaps),
		counter("UBX frames / errors", (s) => s.ubxFrames + " / " + s.ubxErrors),
		counter("GNSS baud", (s) => s.gpsBaud),
		counter("Link rx / errors", (s) => s.linkRxFrames + " / " + s.linkRxErrors),
		counter("TX drops", (s) => s.txDrops),
		counter("Last reset", (s) => {
			const fault = s.faultPc ? ", fault at 0x" + s.faultPc.toString(16) : "";
			const watchdog = s.lastCheckpoint ? ", watchdog in step " + s.lastCheckpoint : "";
			return "0x" + s.resetCause.toString(16) + fault + watchdog;
		}),
		el("div", { class: "buttons" },
			el("span", { class: "label" }, "IMU rate"),
			list(() => IMU_RATES, (hz) => hz, (hz) => {
				return el("button", {
					class: () => (store.status && store.status.imuRate === hz ? "active" : ""),
					onclick: () => link.send(messages.imuRate(hz))
				}, hz + " Hz");
			})),
		el("h3", {}, "ESP32-C3"),
		widgets.field("Link", () => (store.c3 ? "up " + fixed(store.c3.uptime, 0, "s") : "no status")),
		widgets.field("WiFi", () => {
			if(!store.c3) {
				return "—";
			}
			const rssi = store.c3.wifiMode === "client" ? ", " + store.c3.rssi + " dBm" : "";
			return store.c3.wifiMode + " " + store.c3.ip + rssi;
		}),
		widgets.field("Clients", () => (store.c3 ? String(store.c3.clients) : "—")),
		widgets.field("UART rx / errors", () => (store.c3 ? store.c3.uartRxFrames + " / " + store.c3.uartRxErrors : "—")),
		widgets.field("UDP tx / drops", () => (store.c3 ? store.c3.udpTx + " / " + store.c3.drops : "—")),
		el("div", { class: "buttons" },
			el("button", { onclick: () => link.send(messages.espReset()) }, "Reset C3")));
};

module.exports = system;
