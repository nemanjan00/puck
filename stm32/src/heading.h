#pragma once

#include "puck_proto.h"

/* Every IMU output frame (sensor axes, as emitted) */
void heading_imu(const puck_imu_t *s);
/* Every UBX-NAV-PVT payload */
void heading_pvt(uint64_t t_us, const uint8_t *pvt, uint16_t len);
void heading_get(puck_att_t *out);
