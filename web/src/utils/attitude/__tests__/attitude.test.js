const attitude = require("..");

// Samples logged on the owner's board (sensor axes, m/s²)
const NOSE_DOWN = [0.06, 9.13, 3.84];
const RIGHT_DOWN = [8.38, -0.11, 4.60];
const FLAT = [-0.06, -0.54, 9.73];

describe("attitude", () => {
	test("flat is level", () => {
		const t = attitude.tilt(attitude.toBoard(FLAT));
		expect(Math.abs(t.pitch)).toBeLessThan(5);
		expect(Math.abs(t.roll)).toBeLessThan(5);
	});

	test("nose down is negative pitch, not roll", () => {
		const t = attitude.tilt(attitude.toBoard(NOSE_DOWN));
		expect(t.pitch).toBeLessThan(-45);
		expect(Math.abs(t.roll)).toBeLessThan(5);
	});

	test("right side down is positive roll, not pitch", () => {
		const t = attitude.tilt(attitude.toBoard(RIGHT_DOWN));
		expect(t.roll).toBeGreaterThan(45);
		expect(Math.abs(t.pitch)).toBeLessThan(5);
	});
});
