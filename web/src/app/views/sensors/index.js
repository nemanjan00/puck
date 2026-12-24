const el = require("@nemanjan00/qrp").el;
const spark = require("@nemanjan00/qrp/spark").spark;

const store = require("../../store");
const widgets = require("../widgets");
const fixed = widgets.fixed;

/* International standard atmosphere, sea level 1013.25 hPa */
const altitude = (pressure) => {
	return 44330 * (1 - Math.pow(pressure / 101325, 0.1903));
};

const sensors = () => {
	return widgets.panel("Barometer, compass & timing",
		el("div", { class: "chart small" },
			el("div", { class: "plot" }, spark(() => store.plots.pressure, { responsive: true, strokeWidth: 1.5 }))),
		widgets.field("Pressure", () => fixed(store.baro && store.baro.pressure / 100, 2, "hPa")),
		widgets.field("Temperature", () => fixed(store.baro && store.baro.temp, 2, "°C")),
		widgets.field("Pressure altitude", () => fixed(store.baro && altitude(store.baro.pressure), 1, "m")),
		el("h3", {}, "Compass (raw, chip axes, uncalibrated)"),
		widgets.field("Field", () => {
			if(!store.mag) {
				return "not connected";
			}
			return store.mag.field.map((v) => fixed(v, 1)).join(" / ") + " µT";
		}),
		widgets.field("Strength", () => {
			if(!store.mag) {
				return "—";
			}
			return fixed(store.mag.strength, 1, "µT") + (store.mag.overflow ? " (clipped)" : "");
		}, () => (store.mag && store.mag.overflow ? "warn" : "")),
		el("h3", {}, "Clock sync"),
		widgets.field("Device booted at (laptop clock)", () => {
			if(store.timesync.offsetMs === null) {
				return "—";
			}
			return new Date(-store.timesync.offsetMs).toISOString().replace("T", " ").slice(0, 23);
		}),
		widgets.field("Round trip (last / best)", () => {
			return fixed(store.timesync.rttMs, 1) + " / " + fixed(store.timesync.bestRttMs, 1, "ms");
		}),
		widgets.field("Sync jitter", () => fixed(store.timesync.jitterMs, 2, "ms")),
		el("h3", {}, "GPS time"),
		widgets.field("Laptop clock − GPS", () => {
			if(store.gpsTime.laptopErrorMs === null) {
				return "needs a GNSS time fix";
			}
			return fixed(store.gpsTime.laptopErrorMs, 1, "ms");
		}, () => {
			if(store.gpsTime.laptopErrorMs === null) {
				return "";
			}
			if(Math.abs(store.gpsTime.laptopErrorMs) < 20) {
				return "ok";
			}
			return "warn";
		}),
		widgets.field("Reference", () => store.gpsTime.source || "—"));
};

module.exports = sensors;
