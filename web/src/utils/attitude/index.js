/*
 * ICM-42688P sensor axes -> SpeedyBee F405 Mini board axes.
 *
 * Board frame: x toward the ▲ arrow printed on the FC (forward), y left,
 * z up (out of the component side). The sensor sits rotated 270° on the
 * board (Betaflight GYRO_1_ALIGN CW270_DEG), checked on the owner's board:
 * nose down raised sensor +y, right side down raised sensor +x.
 */

const DEG = 180 / Math.PI;

const toBoard = (sensor) => {
	return [-sensor[1], sensor[0], sensor[2]];
};

/**
 * Pitch and roll from the accelerometer alone (right while not accelerating).
 * @param {number[]} accel specific force in board axes, m/s²
 * @returns {{pitch: number, roll: number}} degrees: pitch nose up +, roll right side down +
 */
const tilt = (accel) => {
	return {
		pitch: Math.atan2(accel[0], Math.hypot(accel[1], accel[2])) * DEG,
		roll: Math.atan2(accel[1], accel[2]) * DEG
	};
};

module.exports = {
	toBoard: toBoard,
	tilt: tilt,
	AXES: ["forward", "left", "up"]
};
