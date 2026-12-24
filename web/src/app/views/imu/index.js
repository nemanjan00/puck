const el = require("@nemanjan00/qrp").el;

const store = require("../../store");
const widgets = require("../widgets");
const fixed = widgets.fixed;

const imu = () => {
	return widgets.panel("IMU (board: forward ▲, left, up)",
		el("h3", {}, "Gyro"),
		widgets.triChart(() => store.plots.gyro, "°/s", 2),
		el("h3", {}, "Accelerometer"),
		widgets.triChart(() => store.plots.accel, "m/s²", 2),
		widgets.field("|a|", () => {
			if(!store.imu) {
				return "—";
			}
			return fixed(Math.hypot(...store.imu.accel), 3, "m/s²");
		}),
		widgets.field("Temperature", () => fixed(store.imu && store.imu.temp, 1, "°C")),
		widgets.field("Window", () => {
			if(!store.imu) {
				return "—";
			}
			return store.imu.n + " samples, " + store.imu.dt + " µs";
		}),
		widgets.field("Device time", () => fixed(store.imu && store.imu.t / 1e6, 3, "s")));
};

module.exports = imu;
