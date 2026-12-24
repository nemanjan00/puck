/*
 * WebSocket fan-out that behaves like the C3's /ws endpoint: whole frames,
 * batched into one binary message every BATCH_MS.
 */
const WebSocketServer = require("ws").WebSocketServer;

const BATCH_MS = 20;

const relay = {
	_server: null,
	_pending: [],

	/**
	 * @param {import("http").Server} httpServer server to attach /ws to
	 * @param {function(Uint8Array): void} onInput called with every message a client sends
	 */
	attach: (httpServer, onInput) => {
		relay._server = new WebSocketServer({ server: httpServer, path: "/ws" });
		relay._server.on("connection", (socket) => {
			console.log("relay: client connected (" + relay._server.clients.size + ")");
			socket.on("message", (data) => {
				onInput(new Uint8Array(data));
			});
		});
		setInterval(relay._flush, BATCH_MS);
	},

	queue: (frame) => {
		relay._pending.push(frame);
	},

	_flush: () => {
		if(!relay._pending.length) {
			return;
		}
		const batch = Buffer.concat(relay._pending.map((frame) => {
			return Buffer.from(frame.buffer, frame.byteOffset, frame.byteLength);
		}));
		relay._pending = [];
		relay._server.clients.forEach((client) => {
			if(client.readyState === 1) {
				client.send(batch);
			}
		});
	}
};

module.exports = relay;
