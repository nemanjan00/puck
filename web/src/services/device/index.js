/*
 * The puck's STM32 over USB CDC. Reopens the port whenever it goes away
 * (reboot, DFU, unplug), so the bridge can stay running.
 */
const SerialPort = require("serialport").SerialPort;

const REOPEN_DELAY_MS = 1000;

const device = {
	_port: null,
	_path: null,
	_listeners: [],

	/**
	 * @param {string} path serial device, e.g. /dev/ttyACM1
	 */
	open: (path) => {
		device._path = path;
		device._connect();
	},

	onData: (listener) => {
		device._listeners.push(listener);
	},

	write: (bytes) => {
		if(!device._port || !device._port.isOpen) {
			return false;
		}
		device._port.write(Buffer.from(bytes));
		return true;
	},

	isOpen: () => {
		return Boolean(device._port && device._port.isOpen);
	},

	_connect: () => {
		const port = new SerialPort({ path: device._path, baudRate: 115200, autoOpen: false });

		port.on("data", (chunk) => {
			const bytes = new Uint8Array(chunk.buffer, chunk.byteOffset, chunk.byteLength);
			device._listeners.forEach((listener) => {
				listener(bytes);
			});
		});

		port.on("close", () => {
			console.log("device: closed, reopening");
			device._port = null;
			setTimeout(device._connect, REOPEN_DELAY_MS);
		});

		port.open((error) => {
			if(error) {
				setTimeout(device._connect, REOPEN_DELAY_MS);
				return;
			}
			// The firmware only streams while DTR is asserted. Opening already
			// raises it on Linux, so a refusal here is harmless.
			port.set({ dtr: true }, () => {});
			device._port = port;
			console.log("device: open on " + device._path);
		});
	}
};

module.exports = device;
