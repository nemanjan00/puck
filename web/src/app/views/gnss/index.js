const el = require("@nemanjan00/qrp").el;
const when = require("@nemanjan00/qrp").when;

const store = require("../../store");
const widgets = require("../widgets");
const fixed = widgets.fixed;

const STALE_MS = 2000;

const fresh = () => {
	return store.pvt && store.now - store.pvtTime < STALE_MS;
};

const fixTone = () => {
	if(!fresh()) {
		return "bad";
	}
	if(store.pvt.fixType >= 3 && store.pvt.fixOk) {
		return "ok";
	}
	return "warn";
};

const details = () => {
	const pvt = () => store.pvt;
	return el("div", {},
		widgets.field("Fix", () => pvt().fix + (pvt().fixOk ? "" : " (not valid)"), fixTone),
		widgets.field("Satellites", () => String(pvt().numSV)),
		widgets.field("Latitude", () => fixed(pvt().lat, 7, "°")),
		widgets.field("Longitude", () => fixed(pvt().lon, 7, "°")),
		widgets.field("Altitude MSL", () => fixed(pvt().heightMsl, 1, "m")),
		widgets.field("Horizontal acc.", () => fixed(pvt().hAcc, 2, "m")),
		widgets.field("Speed", () => fixed(pvt().speed * 3.6, 1, "km/h") + " ± " + fixed(pvt().sAcc * 3.6, 1)),
		widgets.field("Course", () => fixed(pvt().heading, 1, "°") + " ± " + fixed(pvt().headAcc, 1)),
		widgets.field("pDOP", () => fixed(pvt().pDOP, 2)),
		widgets.field("UTC", () => (pvt().validTime ? pvt().time.toISOString().slice(11, 19) : "not valid")),
		el("a", {
			class: "map",
			target: "_blank",
			rel: "noopener",
			href: () => "https://www.openstreetmap.org/?mlat=" + pvt().lat + "&mlon=" + pvt().lon + "#map=17/" + pvt().lat + "/" + pvt().lon
		}, "Open in map"));
};

const gnss = () => {
	return widgets.panel("GNSS",
		when(() => Boolean(store.pvt), (has) => {
			if(has) {
				return details();
			}
			return el("p", { class: "muted" }, () => {
				if(store.status && !store.status.flags.gps) {
					return "No receiver detected (probing at " + store.status.gpsBaud + " baud)";
				}
				return "Waiting for NAV-PVT";
			});
		}),
		widgets.field("Receiver", () => store.gnssVersion || "—"),
		widgets.field("PPS", () => {
			if(!store.pps) {
				return "not connected";
			}
			return "#" + store.pps.count + " at " + fixed(store.pps.t / 1e6, 6, "s");
		}));
};

module.exports = gnss;
