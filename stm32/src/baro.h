#pragma once

#include "puck_proto.h"

int baro_init(void);
int baro_ok(void);
/* Why init failed: step 1 no answer, 2 wrong ID (val), 3 coefficients not ready (val = MEAS_CFG), 4 coefficient read */
void baro_failure(uint8_t *step, uint8_t *val);
/* Checks for a new pressure result (~16 Hz); returns 1 when out was filled */
int baro_poll(puck_baro_t *out);
