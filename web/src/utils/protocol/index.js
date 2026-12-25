/*
 * Puck frame format, mirrors proto/puck_proto.h:
 *
 *   A5 5A | len u16 | type u8 | seq u8 | payload[len] | crc16
 *
 * Little endian, CRC-16/CCITT-FALSE over len..payload.
 * Works on Uint8Array so the same code runs in Node and the browser.
 */

const SYNC0 = 0xA5;
const SYNC1 = 0x5A;
const HEADER_LENGTH = 6;
const CRC_LENGTH = 2;
const MAX_PAYLOAD = 1024;

const types = {
	IMU: 0x01,
	UBX: 0x02,
	PPS: 0x03,
	STATUS: 0x04,
	TIMESYNC: 0x05,
	LOG: 0x06,
	ACK: 0x07,
	BARO: 0x08,
	MAG: 0x09,
	ATT: 0x0A,
	C3_STATUS: 0x40,
	C3_ACK: 0x41,
	C3_LOG: 0x42,
	C3_SCAN: 0x43,

	CMD_TIMESYNC: 0x80,
	CMD_IMU_RATE: 0x81,
	CMD_GPS_UBX: 0x82,
	CMD_REBOOT: 0x83,
	CMD_ESP_BRIDGE: 0x84,
	CMD_ESP_EN: 0x85,

	CMD_C3_PING: 0xC0,
	CMD_C3_OTA_BEGIN: 0xC1,
	CMD_C3_OTA_DATA: 0xC2,
	CMD_C3_OTA_END: 0xC3,
	CMD_C3_REBOOT: 0xC4,
	CMD_C3_WIFI: 0xC5,
	CMD_C3_DOWNLOAD: 0xC6,
	CMD_C3_SCAN: 0xC7
};

const crc16 = (bytes) => {
	return bytes.reduce((acc, byte) => {
		const start = acc ^ (byte << 8);
		return [0, 1, 2, 3, 4, 5, 6, 7].reduce((crc) => {
			if(crc & 0x8000) {
				return ((crc << 1) ^ 0x1021) & 0xFFFF;
			}
			return (crc << 1) & 0xFFFF;
		}, start);
	}, 0xFFFF);
};

const encode = (type, payload, seq) => {
	const body = payload || new Uint8Array(0);
	const frame = new Uint8Array(HEADER_LENGTH + body.length + CRC_LENGTH);
	frame[0] = SYNC0;
	frame[1] = SYNC1;
	frame[2] = body.length & 0xFF;
	frame[3] = body.length >> 8;
	frame[4] = type;
	frame[5] = (seq || 0) & 0xFF;
	frame.set(body, HEADER_LENGTH);
	const crc = crc16(frame.subarray(2, HEADER_LENGTH + body.length));
	frame[HEADER_LENGTH + body.length] = crc & 0xFF;
	frame[HEADER_LENGTH + body.length + 1] = crc >> 8;
	return frame;
};

/*
 * Stream parser: feed it chunks, get back complete frames
 * ({ type, seq, payload, raw }). Bad CRCs are counted and skipped.
 */
const createParser = () => {
	const parser = {
		buffer: new Uint8Array(0),
		frames: 0,
		errors: 0,

		feed: (chunk) => {
			const joined = new Uint8Array(parser.buffer.length + chunk.length);
			joined.set(parser.buffer, 0);
			joined.set(chunk, parser.buffer.length);

			const out = [];
			let offset = 0;

			while(joined.length - offset >= HEADER_LENGTH) {
				if(joined[offset] !== SYNC0 || joined[offset + 1] !== SYNC1) {
					offset++;
					continue;
				}

				const length = joined[offset + 2] | (joined[offset + 3] << 8);
				if(length > MAX_PAYLOAD) {
					parser.errors++;
					offset += 2;
					continue;
				}

				const total = HEADER_LENGTH + length + CRC_LENGTH;
				if(joined.length - offset < total) {
					break;
				}

				const raw = joined.slice(offset, offset + total);
				const expected = raw[total - 2] | (raw[total - 1] << 8);
				if(crc16(raw.subarray(2, total - 2)) !== expected) {
					parser.errors++;
					offset += 2;
					continue;
				}

				parser.frames++;
				out.push({
					type: raw[4],
					seq: raw[5],
					payload: raw.subarray(HEADER_LENGTH, HEADER_LENGTH + length),
					raw: raw
				});
				offset += total;
			}

			parser.buffer = joined.slice(offset);
			return out;
		}
	};

	return parser;
};

module.exports = {
	types: types,
	crc16: crc16,
	encode: encode,
	createParser: createParser,
	MAX_PAYLOAD: MAX_PAYLOAD
};
