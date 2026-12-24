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
 * Three axes layered on one shared y scale, plus a legend with live values.
 * @param {function(): number[][]} source thunk returning [x[], y[], z[]]
 * @param {string} unit
 * @param {number} digits
 */
const triChart = (source, unit, digits) => {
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
			return axis + " " + fixed(values[values.length - 1], digits, unit);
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
	triChart: triChart
};
