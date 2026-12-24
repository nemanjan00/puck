#pragma once

#include <stdint.h>

#include "puck_proto.h"

/* ICM-42688P runs at 1 kHz; samples are averaged down to the output rate */
#define IMU_ODR_HZ 1000

int imu_init(void);
int imu_ok(void);
/* Output rate, must divide IMU_ODR_HZ. Returns the rate actually set. */
uint16_t imu_set_rate(uint16_t hz);
uint16_t imu_rate(void);
/* Pops one averaged window, filled in by the data-ready interrupt */
int imu_pop(puck_imu_t *out);

uint32_t imu_samples(void);
uint32_t imu_gaps(void);
