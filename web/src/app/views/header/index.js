const el = require("@nemanjan00/qrp").el;

const store = require("../../store");

const header = () => {
	return el("header", {},
		el("h1", {}, "Puck"),
		el("span", { class: () => "conn " + store.connection.state }, () => store.connection.state),
		el("span", { class: "muted" }, () => {
			return store.connection.framesPerSecond + " frames/s, " + store.connection.crcErrors + " CRC errors";
		}),
		el("span", { class: "muted" }, () => store.lastAck));
};

module.exports = header;
