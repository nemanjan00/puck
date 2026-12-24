const protocol = require("../../protocol");
const messages = require("..");

const frameOf = (type, build, length) => {
	const payload = new Uint8Array(length);
	build(new DataView(payload.buffer));
	return protocol.createParser().feed(protocol.encode(type, payload))[0];
};

describe("messages", () => {
	test("decodes IMU", () => {
		const frame = frameOf(protocol.types.IMU, (dv) => {
			dv.setBigUint64(0, 5000000n, true);
			dv.setUint32(8, 5000, true);
			dv.setUint8(12, 5);
			dv.setFloat32(13, 0.5, true);
			dv.setFloat32(33, 9.75, true);
			dv.setInt16(37, 2731, true);
		}, 39);
		const imu = messages.decode(frame);
		expect(imu.kind).toBe("imu");
		expect(imu.t).toBe(5000000);
		expect(imu.n).toBe(5);
		expect(imu.gyro[0]).toBeCloseTo(0.5);
		expect(imu.accel[2]).toBeCloseTo(9.75);
		expect(imu.temp).toBeCloseTo(27.31);
	});

	test("decodes NAV-PVT inside a UBX frame", () => {
		const frame = frameOf(protocol.types.UBX, (dv) => {
			dv.setBigUint64(0, 42n, true);
			dv.setUint8(8, 0x01);
			dv.setUint8(9, 0x07);
			const pvt = 10;
			dv.setUint16(pvt + 4, 2026, true);
			dv.setUint8(pvt + 6, 12);
			dv.setUint8(pvt + 7, 24);
			dv.setUint8(pvt + 20, 3);
			dv.setUint8(pvt + 23, 14);
			dv.setInt32(pvt + 24, 204512345, true);
			dv.setInt32(pvt + 28, 448123456, true);
			dv.setUint32(pvt + 40, 1500, true);
			dv.setInt32(pvt + 60, 13890, true);
			dv.setInt32(pvt + 64, 9012345, true);
		}, 10 + 92);
		const ubx = messages.decode(frame);
		expect(ubx.pvt.fix).toBe("3D");
		expect(ubx.pvt.numSV).toBe(14);
		expect(ubx.pvt.lat).toBeCloseTo(44.8123456, 6);
		expect(ubx.pvt.lon).toBeCloseTo(20.4512345, 6);
		expect(ubx.pvt.hAcc).toBeCloseTo(1.5);
		expect(ubx.pvt.speed).toBeCloseTo(13.89);
		expect(ubx.pvt.heading).toBeCloseTo(90.12345);
	});

	test("decodes MAG", () => {
		const frame = frameOf(protocol.types.MAG, (dv) => {
			dv.setBigUint64(0, 7n, true);
			dv.setFloat32(8, 30, true);
			dv.setFloat32(12, 0, true);
			dv.setFloat32(16, -40, true);
			dv.setUint8(20, 1);
		}, 21);
		const mag = messages.decode(frame);
		expect(mag.kind).toBe("mag");
		expect(mag.strength).toBeCloseTo(50);
		expect(mag.overflow).toBe(true);
	});

	test("decodes a WiFi scan", () => {
		const ssid = new TextEncoder().encode("home");
		const payload = new Uint8Array([1, 0xC4, 6, 3, ssid.length, ...ssid]);
		const scan = messages.decode(protocol.createParser().feed(protocol.encode(protocol.types.C3_SCAN, payload))[0]);
		expect(scan.networks).toEqual([{ rssi: -60, channel: 6, auth: "WPA2", open: false, ssid: "home" }]);
	});

	test("builds a WiFi config frame", () => {
		const frame = messages.wifiConfig({ mode: "client", ssid: "net", password: "pw" });
		const parsed = protocol.createParser().feed(frame)[0];
		expect(parsed.type).toBe(protocol.types.CMD_C3_WIFI);
		expect(Array.from(parsed.payload)).toEqual([2, 110, 101, 116, 0, 112, 119, 0]);
	});
});
