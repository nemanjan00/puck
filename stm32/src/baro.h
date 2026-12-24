#pragma once

#include "puck_proto.h"

int baro_init(void);
int baro_ok(void);
/* Checks for a new pressure result (~16 Hz); returns 1 when out was filled */
int baro_poll(puck_baro_t *out);
