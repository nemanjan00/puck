#pragma once

#include <stddef.h>
#include <stdint.h>

/* gpsd-compatible JSON server on GPSD_PORT (TPV from NAV-PVT, SKY from NAV-SAT) */
void gpsd_init(void);
/* Every frame from the STM32 passes here; only UBX NAV-PVT/NAV-SAT are used */
void gpsd_feed(const uint8_t *frame, size_t len);
uint8_t gpsd_clients(void);
/* Clients closed because a send did not go through whole */
uint32_t gpsd_drops(void);
