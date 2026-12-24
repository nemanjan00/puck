const el = require("@nemanjan00/qrp").el;
const list = require("@nemanjan00/qrp").list;
const state = require("@nemanjan00/qrp").state;

const store = require("../../store");
const messages = require("../../../utils/messages");
const widgets = require("../widgets");
const fixed = widgets.fixed;

const IMU_RATES = [50, 100, 200, 500, 1000];
const OTA_PATH = "/ota";

/*
 * Upload a C3 firmware image to the puck (served by the C3 only, not by the
 * laptop bridge). The C3 flashes the other OTA slot, reboots into it, and
 * rolls back if the new image doesn't run for 10 s.
 */
const firmwareUpdate = () => {
	const ota = state({ file: null, message: "", busy: false });

	const upload = (event) => {
		event.preventDefault();
		if(!ota.file) {
			ota.message = "Choose firmware.bin first";
			return;
		}
		ota.busy = true;
		ota.message = "Uploading " + Math.round(ota.file.size / 1024) + " KB…";
		fetch(OTA_PATH, { method: "POST", body: ota.file })
			.then((response) => {
				return response.text().then((text) => {
					if(!response.ok) {
						throw new Error(text || response.statusText);
					}
					ota.message = "Done: " + text.trim() + ". The page reconnects when the puck is back.";
				});
			})
			.catch((error) => {
				ota.message = "Failed: " + error.message;
			})
			.then(() => {
				ota.busy = false;
			});
	};

	return el("form", { class: "join", onsubmit: upload },
		el("input", {
			type: "file",
			accept: ".bin",
			onchange: (event) => {
				ota.file = event.target.files[0] || null;
			}
		}),
		el("button", { type: "submit", disabled: () => ota.busy }, "Update C3 firmware"),
		el("span", { class: "muted" }, () => ota.message));
};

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
			el("button", { onclick: () => link.send(messages.espReset()) }, "Reset C3")),
		firmwareUpdate());
};

module.exports = system;
