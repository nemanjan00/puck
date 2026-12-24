/*
 * WiFi setup for the C3: scan, pick a network, save. The C3 reboots and
 * joins it; if that fails it falls back to its own access point.
 */
const el = require("@nemanjan00/qrp").el;
const list = require("@nemanjan00/qrp").list;
const when = require("@nemanjan00/qrp").when;

const store = require("../../store");
const messages = require("../../../utils/messages");
const widgets = require("../widgets");

const SCAN_TIMEOUT_MS = 8000;

const bars = (rssi) => {
	if(rssi > -55) {
		return "▂▄▆█";
	}
	if(rssi > -67) {
		return "▂▄▆";
	}
	if(rssi > -78) {
		return "▂▄";
	}
	return "▂";
};

/**
 * @param {Object} link from ../../link, used to send commands
 */
const wifi = (link) => {
	const wifiState = store.wifi;

	const scan = () => {
		if(!link.send(messages.wifiScan())) {
			wifiState.message = "Not connected";
			return;
		}
		wifiState.scanning = true;
		wifiState.message = "";
		setTimeout(() => {
			if(wifiState.scanning) {
				wifiState.scanning = false;
				wifiState.message = "No scan result (is the C3 running puck firmware?)";
			}
		}, SCAN_TIMEOUT_MS);
	};

	const save = (event) => {
		event.preventDefault();
		link.send(messages.wifiConfig({ mode: "client", ssid: wifiState.selected, password: wifiState.password }));
		wifiState.message = "Saved. The puck reboots and joins \"" + wifiState.selected + "\"; if that fails it is back on its own access point.";
	};

	const accessPoint = () => {
		link.send(messages.wifiConfig({ mode: "ap" }));
		wifiState.message = "Saved. The puck reboots into its own access point.";
	};

	return widgets.panel("WiFi",
		el("div", { class: "buttons" },
			el("button", { onclick: scan, disabled: () => wifiState.scanning }, () => (wifiState.scanning ? "Scanning…" : "Scan")),
			el("button", { onclick: accessPoint }, "Use own access point")),
		el("ul", { class: "networks" },
			list(() => wifiState.networks, (network) => network.ssid + ":" + network.channel, (network) => {
				return el("li", {
					class: () => (wifiState.selected === network.ssid ? "selected" : ""),
					onclick: () => {
						wifiState.selected = network.ssid;
						wifiState.password = "";
					}
				},
				el("span", { class: "ssid" }, network.ssid || "(hidden)"),
				el("span", { class: "muted" }, bars(network.rssi) + " " + network.rssi + " dBm ch" + network.channel + " " + network.auth));
			})),
		when(() => Boolean(wifiState.selected), (selected) => {
			if(!selected) {
				return null;
			}
			return el("form", { class: "join", onsubmit: save },
				el("span", {}, () => "Join " + wifiState.selected),
				el("input", {
					type: "password",
					placeholder: "password",
					value: () => wifiState.password,
					oninput: (event) => {
						wifiState.password = event.target.value;
					}
				}),
				el("button", { type: "submit" }, "Save & reboot"));
		}),
		el("p", { class: "muted" }, () => wifiState.message));
};

module.exports = wifi;
