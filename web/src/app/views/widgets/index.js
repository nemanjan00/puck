/*
 * Small building blocks shared by the panels.
 */
const el = require("@nemanjan00/qrp").el;
const list = require("@nemanjan00/qrp").list;
const spark = require("@nemanjan00/qrp/spark").spark;
const palette = require("@nemanjan00/qrp/scale").palette;

const COLORS = [palette[1], palette[2], palette[5]];
const AXES = ["fwd", "left", "up"];

const panel = (title, ...children) => {
	return el("section", { class: "panel" }, el("h2", {}, title), ...children);
};

/**
 * One label/value line.
 * @param {string} label
 * @param {function(): string} value thunk, so the line stays live
 * @param {function(): string} [tone] thunk returning "ok" | "warn" | "bad" | ""
 */
const field = (label, value, tone) => {
	return el("div", { class: "field" },
		el("span", { class: "label" }, label),
		el("span", { class: () => "value " + (tone ? tone() : "") }, value));
};

const flag = (label, on) => {
	return el("span", { class: () => "flag " + (on() ? "ok" : "bad") }, label);
};

const fixed = (value, digits, unit) => {
	if(value === null || value === undefined || Number.isNaN(value)) {
		return "—";
	}
	return value.toFixed(digits) + (unit ? " " + unit : "");
};

const FIGURE_SPACE = "\u2007";

/**
 * Number with a sign and a fixed width, so live values don't change length
 * (and lines don't rewrap) as they move: "+ 9.8", "−13.4".
 * @param {number} value
 * @param {number} digits decimals
 * @param {number} intWidth digits reserved before the point
 */
const signed = (value, digits, intWidth) => {
	if(value === null || value === undefined || Number.isNaN(value)) {
		return "—";
	}
	const sign = value < 0 ? "\u2212" : "+";
	const body = Math.abs(value).toFixed(digits);
	const intPart = body.split(".")[0];
	const pad = FIGURE_SPACE.repeat(Math.max(0, intWidth - intPart.length));
	return sign + pad + body;
};

const extent = (seriesList) => {
	const values = seriesList.reduce((all, values) => {
		return all.concat(values);
	}, []);
	if(!values.length) {
		return [-1, 1];
	}
	const min = Math.min(...values);
	const max = Math.max(...values);
	const pad = Math.max((max - min) * 0.1, 0.01);
	return [min - pad, max + pad];
};

/**
 * Three axes layered on one shared y scale, plus a legend with live values
 * (fixed width; the unit belongs in the chart's heading).
 * @param {function(): number[][]} source thunk returning [x[], y[], z[]]
 * @param {number} digits
 * @param {number} intWidth digits reserved before the point
 */
const triChart = (source, digits, intWidth) => {
	const domain = () => extent(source());
	const layers = AXES.map((_, axis) => {
		return spark(() => source()[axis], {
			yDomain: domain,
			responsive: true,
			stroke: COLORS[axis],
			strokeWidth: 1.5,
			class: "layer"
		});
	});
	const legend = list(() => AXES, (axis) => axis, (axis) => {
		const index = AXES.indexOf(axis);
		return el("span", { style: "color: " + COLORS[index] }, () => {
			const values = source()[index];
			return axis + " " + signed(values[values.length - 1], digits, intWidth);
		});
	});
	return el("div", { class: "chart" },
		el("div", { class: "plot" }, ...layers),
		el("div", { class: "legend" }, legend));
};

module.exports = {
	panel: panel,
	field: field,
	flag: flag,
	fixed: fixed,
	signed: signed,
	triChart: triChart
};
