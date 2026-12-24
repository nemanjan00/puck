/*
 * Satellites from UBX-NAV-SAT: a sky plot (north up, elevation as rings),
 * signal strength per satellite, and counts per constellation.
 */
const el = require("@nemanjan00/qrp").el;
const list = require("@nemanjan00/qrp").list;
const palette = require("@nemanjan00/qrp/scale").palette;

const store = require("../../store");
const widgets = require("../widgets");

const STALE_MS = 3000;
const SKY_R = 54;
const CNO_MAX = 50;
const RINGS = [0, 30, 60];
const COLORS = { GPS: palette[1], Galileo: palette[2], SBAS: palette[3], QZSS: palette[5], GLONASS: palette[4], BeiDou: palette[6] };

const fresh = () => {
	return Boolean(store.sky) && store.now - store.skyTime < STALE_MS;
};

const sats = () => {
	if(!fresh()) {
		return [];
	}
	return store.sky.sats;
};

const color = (sat) => {
	return COLORS[sat.gnss] || "currentColor";
};

const key = (sat) => {
	return sat.gnssId + ":" + sat.svId;
};

const position = (sat) => {
	const r = SKY_R * (90 - Math.max(0, sat.elevation)) / 90;
	const a = sat.azimuth * Math.PI / 180;
	return { x: r * Math.sin(a), y: -r * Math.cos(a) };
};

const skyPlot = () => {
	return el("svg", { viewBox: "-62 -62 124 124", class: "sky" },
		list(() => RINGS, (e) => e, (e) => el("circle", { r: SKY_R * (90 - e) / 90, class: "sky-ring" })),
		el("line", { x1: 0, y1: -SKY_R, x2: 0, y2: SKY_R, class: "sky-ring" }),
		el("line", { x1: -SKY_R, y1: 0, x2: SKY_R, y2: 0, class: "sky-ring" }),
		el("text", { y: -SKY_R - 2, class: "sky-label" }, "N"),
		list(() => sats().filter((s) => s.elevation >= 0 && s.cno > 0), key, (sat) => {
			const p = position(sat);
			return el("g", { transform: "translate(" + p.x.toFixed(1) + " " + p.y.toFixed(1) + ")" },
				el("circle", {
					r: 4,
					fill: () => (sat.used ? color(sat) : "none"),
					stroke: color(sat),
					"stroke-width": 1.4
				}),
				el("text", { y: -5.5, class: "sky-id" }, String(sat.svId)));
		}));
};

const bars = () => {
	return el("div", { class: "cno" },
		list(() => sats().filter((s) => s.cno > 0).slice().sort((a, b) => a.gnssId - b.gnssId || a.svId - b.svId), key, (sat) => {
			return el("div", { class: "cno-bar", title: sat.gnss + " " + sat.svId + ": " + sat.cno + " dBHz" },
				el("div", {
					class: "cno-fill",
					style: () => "height:" + Math.min(100, sat.cno / CNO_MAX * 100).toFixed(0) + "%;background:" +
						(sat.used ? color(sat) : "transparent") + ";border-color:" + color(sat)
				}),
				el("span", {}, String(sat.svId)));
		}));
};

const constellations = () => {
	const counts = sats().reduce((acc, sat) => {
		const c = acc[sat.gnss] || { seen: 0, used: 0 };
		return Object.assign({}, acc, { [sat.gnss]: { seen: c.seen + (sat.cno > 0 ? 1 : 0), used: c.used + (sat.used ? 1 : 0) } });
	}, {});
	return Object.keys(counts).map((name) => {
		return { name: name, seen: counts[name].seen, used: counts[name].used };
	});
};

const satellites = () => {
	return widgets.panel("Satellites",
		el("div", { class: "sky-wrap" }, skyPlot(), bars()),
		list(constellations, (c) => c.name, (c) => {
			return widgets.field(c.name, () => {
				const now = constellations().find((x) => x.name === c.name) || c;
				return now.used + " used / " + now.seen + " seen";
			});
		}),
		el("p", { class: "muted" }, () => {
			if(!fresh()) {
				return "Waiting for NAV-SAT (needs GNSS)";
			}
			if(!sats().length) {
				return "No satellites tracked yet: needs sky view";
			}
			return "Filled: used in the fix · bar height: C/N0 (" + CNO_MAX + " dBHz full)";
		}));
};

module.exports = satellites;
