const protocol = require("..");

const fromHex = (hex) => {
	return Uint8Array.from(hex.match(/../g).map((byte) => {
		return parseInt(byte, 16);
	}));
};

// BARO frame produced by tools/puck.py: seq 7, t=123456789, 100134.5 Pa, 27.25 C
const PYTHON_FRAME = "a55a1000080715cd5b07000000004093c3470000da41fb2e";

describe("protocol", () => {
	test("crc16 matches the CCITT-FALSE check value", () => {
		expect(protocol.crc16(new TextEncoder().encode("123456789"))).toBe(0x29B1);
	});

	test("encode matches the Python reference encoder", () => {
		const payload = fromHex(PYTHON_FRAME).subarray(6, 22);
		const frame = protocol.encode(protocol.types.BARO, payload, 7);
		expect(Buffer.from(frame).toString("hex")).toBe(PYTHON_FRAME);
	});

	test("parser reassembles frames split across chunks and skips garbage", () => {
		const parser = protocol.createParser();
		const frame = fromHex(PYTHON_FRAME);
		const stream = new Uint8Array([0x00, 0xA5, 0x11, ...frame, ...frame]);
		const first = parser.feed(stream.subarray(0, 10));
		const rest = parser.feed(stream.subarray(10));
		expect(first.length + rest.length).toBe(2);
		expect(rest[0].type).toBe(protocol.types.BARO);
		expect(rest[0].seq).toBe(7);
		expect(parser.errors).toBe(0);
	});

	test("parser rejects a corrupted frame", () => {
		const parser = protocol.createParser();
		const frame = fromHex(PYTHON_FRAME);
		frame[10] ^= 0xFF;
		expect(parser.feed(frame)).toEqual([]);
		expect(parser.errors).toBe(1);
	});
});
