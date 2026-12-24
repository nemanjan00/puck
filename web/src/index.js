/*
 * Dev bridge: serves the dashboard and a /ws endpoint fed from the STM32's
 * USB port, so the dashboard works on the laptop without the C3.
 *
 *   SERIAL_PORT=/dev/ttyACM1 PORT=8420 yarn web
 */
const fs = require("fs");
const http = require("http");
const path = require("path");

const device = require("./services/device");
const relay = require("./services/relay");
const protocol = require("./utils/protocol");

const SERIAL_PORT = process.env.SERIAL_PORT || "/dev/ttyACM1";
const PORT = Number(process.env.PORT || 8420);
const DASHBOARD = path.join(__dirname, "..", "dist", "index.html");

const server = http.createServer((request, response) => {
	if(request.url !== "/" && request.url !== "/index.html") {
		response.writeHead(404);
		response.end();
		return;
	}
	fs.readFile(DASHBOARD, (error, html) => {
		if(error) {
			response.writeHead(500, { "content-type": "text/plain" });
			response.end("dashboard not built: run yarn build\n");
			return;
		}
		response.writeHead(200, { "content-type": "text/html", "cache-control": "no-store" });
		response.end(html);
	});
});

const parser = protocol.createParser();

device.onData((chunk) => {
	parser.feed(chunk).forEach((frame) => {
		relay.queue(frame.raw);
	});
});

relay.attach(server, (input) => {
	device.write(input);
});

device.open(SERIAL_PORT);
server.listen(PORT, () => {
	console.log("bridge: http://localhost:" + PORT + " <-> " + SERIAL_PORT);
});
