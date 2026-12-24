/*
 * Rolling buffers for plots. Samples land here at full rate without touching
 * reactive state; snapshot() hands the views a small, frozen copy.
 */
const attitude = require("../../utils/attitude");

const WINDOW = 600;
const PRESSURE_WINDOW = 300;
const PLOT_POINTS = 150;

const ring = (size) => {
	return { size: size, values: [] };
};

const push = (buffer, value) => {
	buffer.values.push(value);
	if(buffer.values.length > buffer.size) {
		buffer.values.splice(0, buffer.values.length - buffer.size);
	}
};

const decimate = (values, points) => {
	if(values.length <= points) {
		return values.slice();
	}
	const step = values.length / points;
	return Array.from({ length: points }).map((_, i) => {
		return values[Math.floor(i * step)];
	});
};

const buffers = {
	gyro: [ring(WINDOW), ring(WINDOW), ring(WINDOW)],
	accel: [ring(WINDOW), ring(WINDOW), ring(WINDOW)],
	pressure: ring(PRESSURE_WINDOW)
};

const series = {
	addImu: (imu) => {
		attitude.toBoard(imu.gyro).forEach((value, axis) => {
			push(buffers.gyro[axis], value * 180 / Math.PI);
		});
		attitude.toBoard(imu.accel).forEach((value, axis) => {
			push(buffers.accel[axis], value);
		});
	},

	addPressure: (pressure) => {
		push(buffers.pressure, pressure);
	},

	snapshot: () => {
		return Object.freeze({
			gyro: buffers.gyro.map((buffer) => {
				return decimate(buffer.values, PLOT_POINTS);
			}),
			accel: buffers.accel.map((buffer) => {
				return decimate(buffer.values, PLOT_POINTS);
			}),
			pressure: decimate(buffers.pressure.values, PLOT_POINTS)
		});
	}
};

module.exports = series;
