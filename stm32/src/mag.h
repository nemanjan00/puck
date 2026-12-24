#pragma once

#include "puck_proto.h"

/* QMC5883L compass on the GPS module (I2C1, 0x0D); optional */
int mag_init(void);
int mag_ok(void);
/* Returns 1 when out was filled with a new sample (50 Hz) */
int mag_poll(puck_mag_t *out);
