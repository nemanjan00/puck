/*
 * Decoders for every puck message and builders for host commands.
 * Layouts mirror the packed structs in proto/puck_proto.h.
 */
const protocol = require("../protocol");

const types = protocol.types;

const STATUS_FLAGS = {
	imu: 1 << 0,
	gps: 1 << 1,
	gpsConfigured: 1 << 2,
	bridge: 1 << 3,
	usb: 1 << 4,
	baro: 1 << 5,
	mag: 1 << 6
};

const FIX_TYPES = ["no fix", "dead reckoning", "2D", "3D", "GNSS + DR", "time only"];
const WIFI_MODES = ["off", "AP", "client"];
const WIFI_AUTH = ["open", "WEP", "WPA", "WPA2", "WPA/WPA2", "WPA2-Ent", "WPA3", "WPA2/WPA3", "WAPI", "OWE"];

const view = (payload) => {
	return new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
};

const u64 = (dv, offset) => {
	return Number(dv.getBigUint64(offset, true));
};

const ascii = (bytes) => {
	return Array.from(bytes).map((b) => {
		return String.fromCharCode(b);
	}).join("");
};

const navPvt = (payload) => {
	const dv = view(payload);
	return {
		iTOW: dv.getUint32(0, true),
		time: new Date(Date.UTC(dv.getUint16(4, true), dv.getUint8(6) - 1, dv.getUint8(7),
			dv.getUint8(8), dv.getUint8(9), dv.getUint8(10))),
		validTime: (dv.getUint8(11) & 0x03) === 0x03,
		nano: dv.getInt32(16, true),
		fixType: dv.getUint8(20),
		fix: FIX_TYPES[dv.getUint8(20)] || "unknown",
		fixOk: (dv.getUint8(21) & 0x01) === 0x01,
		numSV: dv.getUint8(23),
		lon: dv.getInt32(24, true) * 1e-7,
		lat: dv.getInt32(28, true) * 1e-7,
		heightMsl: dv.getInt32(36, true) / 1000,
		hAcc: dv.getUint32(40, true) / 1000,
		vAcc: dv.getUint32(44, true) / 1000,
		velN: dv.getInt32(48, true) / 1000,
		velE: dv.getInt32(52, true) / 1000,
		velD: dv.getInt32(56, true) / 1000,
		speed: dv.getInt32(60, true) / 1000,
		heading: dv.getInt32(64, true) * 1e-5,
		sAcc: dv.getUint32(68, true) / 1000,
		headAcc: dv.getUint32(72, true) * 1e-5,
		pDOP: dv.getUint16(76, true) * 0.01
	};
};

const GNSS_NAMES = { 0: "GPS", 1: "SBAS", 2: "Galileo", 3: "BeiDou", 4: "IMES", 5: "QZSS", 6: "GLONASS", 7: "NavIC" };

/* UBX-NAV-SAT: every satellite the receiver tracks */
const navSat = (payload) => {
	const dv = view(payload);
	const count = dv.getUint8(5);
	const sats = Array.from({ length: count })
		.map((_, i) => 8 + 12 * i)
		.filter((offset) => offset + 12 <= payload.length)
		.map((offset) => {
			const flags = dv.getUint32(offset + 8, true);
			const gnssId = dv.getUint8(offset);
			return {
				gnss: GNSS_NAMES[gnssId] || "GNSS " + gnssId,
				gnssId: gnssId,
				svId: dv.getUint8(offset + 1),
				cno: dv.getUint8(offset + 2),
				elevation: dv.getInt8(offset + 3),
				azimuth: dv.getInt16(offset + 4, true),
				quality: flags & 0x07,
				used: (flags & 0x08) !== 0,
				healthy: ((flags >> 4) & 0x03) !== 2
			};
		});
	return {
		iTOW: dv.getUint32(0, true),
		sats: sats
	};
};

const decoders = {};

decoders[types.IMU] = (payload) => {
	const dv = view(payload);
	return {
		kind: "imu",
		t: u64(dv, 0),
		dt: dv.getUint32(8, true),
		n: dv.getUint8(12),
		gyro: [0, 1, 2].map((i) => {
			return dv.getFloat32(13 + 4 * i, true);
		}),
		accel: [0, 1, 2].map((i) => {
			return dv.getFloat32(25 + 4 * i, true);
		}),
		temp: dv.getInt16(37, true) / 100
	};
};

decoders[types.UBX] = (payload) => {
	const dv = view(payload);
	const cls = dv.getUint8(8);
	const id = dv.getUint8(9);
	const body = payload.subarray(10);
	const message = {
		kind: "ubx",
		t: u64(dv, 0),
		cls: cls,
		id: id,
		length: body.length
	};

	if(cls === 0x01 && id === 0x07 && body.length >= 92) {
		message.pvt = navPvt(body);
	} else if(cls === 0x01 && id === 0x35 && body.length >= 8) {
		message.sky = navSat(body);
	} else if(cls === 0x0A && id === 0x04) {
		message.version = ascii(body.subarray(0, 30)).split("\0")[0];
	}

	return message;
};

decoders[types.PPS] = (payload) => {
	const dv = view(payload);
	return {
		kind: "pps",
		t: u64(dv, 0),
		count: dv.getUint32(8, true)
	};
};

decoders[types.STATUS] = (payload) => {
	const dv = view(payload);
	const flags = dv.getUint32(8, true);
	const flagMap = {};
	Object.keys(STATUS_FLAGS).forEach((name) => {
		flagMap[name] = (flags & STATUS_FLAGS[name]) !== 0;
	});

	return {
		kind: "status",
		t: u64(dv, 0),
		flags: flagMap,
		gpsBaud: dv.getUint32(12, true),
		imuSamples: dv.getUint32(16, true),
		imuGaps: dv.getUint32(20, true),
		ubxFrames: dv.getUint32(24, true),
		ubxErrors: dv.getUint32(28, true),
		linkRxFrames: dv.getUint32(32, true),
		linkRxErrors: dv.getUint32(36, true),
		txDrops: dv.getUint32(40, true),
		vbat: dv.getUint16(44, true) / 1000,
		imuRate: dv.getUint16(46, true),
		resetCause: dv.getUint8(48),
		firmware: dv.getUint8(49),
		faultPc: payload.length >= 54 ? dv.getUint32(50, true) : 0,
		lastCheckpoint: payload.length >= 55 ? dv.getUint8(54) : 0
	};
};

decoders[types.TIMESYNC] = (payload) => {
	const dv = view(payload);
	return {
		kind: "timesync",
		host: u64(dv, 0),
		device: u64(dv, 8)
	};
};

decoders[types.ACK] = (payload) => {
	return {
		kind: "ack",
		command: payload[0],
		ok: payload[1] === 0
	};
};

decoders[types.C3_ACK] = (payload) => {
	return {
		kind: "c3ack",
		command: payload[0],
		ok: payload[1] === 0
	};
};

decoders[types.BARO] = (payload) => {
	const dv = view(payload);
	return {
		kind: "baro",
		t: u64(dv, 0),
		pressure: dv.getFloat32(8, true),
		temp: dv.getFloat32(12, true)
	};
};

decoders[types.MAG] = (payload) => {
	const dv = view(payload);
	const field = [0, 1, 2].map((i) => {
		return dv.getFloat32(8 + 4 * i, true);
	});
	return {
		kind: "mag",
		t: u64(dv, 0),
		field: field,
		strength: Math.hypot(...field),
		overflow: dv.getUint8(20) !== 0
	};
};

const ATT_SOURCES = ["none", "gnss", "gyro"];

/* Vehicle heading from the STM32's gyro + GNSS filter (puck_att_t) */
decoders[types.ATT] = (payload) => {
	const dv = view(payload);
	const source = ATT_SOURCES[dv.getUint8(32)] || "none";
	return {
		kind: "att",
		t: u64(dv, 0),
		heading: source === "none" ? null : dv.getFloat32(8, true),
		headingAcc: source === "none" ? null : dv.getFloat32(12, true),
		pitch: dv.getFloat32(16, true),
		roll: dv.getFloat32(20, true),
		yawRate: dv.getFloat32(24, true),
		gyroBias: dv.getFloat32(28, true),
		source: source,
		stationary: dv.getUint8(33) !== 0
	};
};

decoders[types.C3_STATUS] = (payload) => {
	const dv = view(payload);
	const ip = dv.getUint32(32, true);
	return {
		kind: "c3status",
		uptime: u64(dv, 0) / 1e6,
		uartRxFrames: dv.getUint32(8, true),
		uartRxErrors: dv.getUint32(12, true),
		udpTx: dv.getUint32(16, true),
		drops: dv.getUint32(20, true),
		udpRx: dv.getUint32(24, true),
		rssi: dv.getInt8(28),
		wifiMode: WIFI_MODES[dv.getUint8(29)] || "unknown",
		clients: dv.getUint8(30),
		firmware: dv.getUint8(31),
		ip: [0, 8, 16, 24].map((shift) => {
			return (ip >>> shift) & 0xFF;
		}).join(".")
	};
};

decoders[types.C3_SCAN] = (payload) => {
	const count = payload[0];
	const parsed = Array.from({ length: count }).reduce((acc) => {
		const offset = acc.offset;
		const ssidLength = payload[offset + 3];
		const network = {
			rssi: (payload[offset] << 24) >> 24,
			channel: payload[offset + 1],
			auth: WIFI_AUTH[payload[offset + 2]] || "unknown",
			open: payload[offset + 2] === 0,
			ssid: new TextDecoder().decode(payload.subarray(offset + 4, offset + 4 + ssidLength))
		};
		return {
			offset: offset + 4 + ssidLength,
			networks: acc.networks.concat([network])
		};
	}, { offset: 1, networks: [] });

	return {
		kind: "scan",
		networks: parsed.networks
	};
};

const textDecoder = (kind) => {
	return (payload) => {
		return {
			kind: kind,
			text: new TextDecoder().decode(payload)
		};
	};
};

decoders[types.LOG] = textDecoder("log");
decoders[types.C3_LOG] = textDecoder("c3log");

const decode = (frame) => {
	const decoder = decoders[frame.type];
	if(!decoder) {
		return { kind: "unknown", type: frame.type, length: frame.payload.length };
	}
	return decoder(frame.payload);
};

/* ---- command builders: return complete frames ---- */

const timesync = (hostMicros) => {
	const payload = new Uint8Array(8);
	new DataView(payload.buffer).setBigUint64(0, BigInt(Math.round(hostMicros)), true);
	return protocol.encode(types.CMD_TIMESYNC, payload);
};

const imuRate = (hz) => {
	const payload = new Uint8Array(2);
	new DataView(payload.buffer).setUint16(0, hz, true);
	return protocol.encode(types.CMD_IMU_RATE, payload);
};

const espReset = () => {
	return protocol.encode(types.CMD_ESP_EN, Uint8Array.of(2));
};

const wifiScan = () => {
	return protocol.encode(types.CMD_C3_SCAN);
};

/**
 * WiFi settings for the C3; it reboots to apply them.
 * @param {Object} options
 * @param {string} options.mode "client" (join a network, AP if that fails) or "ap"
 * @param {string} [options.ssid]
 * @param {string} [options.password]
 */
const wifiConfig = (options) => {
	const encoder = new TextEncoder();
	const ssid = encoder.encode(options.ssid || "");
	const password = encoder.encode(options.password || "");
	const payload = new Uint8Array(1 + ssid.length + 1 + password.length + 1);
	if(options.mode === "client") {
		payload[0] = 2;
	} else {
		payload[0] = 1;
	}
	payload.set(ssid, 1);
	payload.set(password, 2 + ssid.length);
	return protocol.encode(types.CMD_C3_WIFI, payload);
};

module.exports = {
	decode: decode,
	navPvt: navPvt,
	navSat: navSat,
	timesync: timesync,
	imuRate: imuRate,
	espReset: espReset,
	wifiScan: wifiScan,
	wifiConfig: wifiConfig,
	FIX_TYPES: FIX_TYPES
};
