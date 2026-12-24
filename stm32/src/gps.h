#pragma once

#include <stdint.h>
#include <stddef.h>

#define GPS_BAUD 230400

typedef void (*gps_frame_cb)(uint64_t t_us, uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len);

void gps_init(gps_frame_cb cb);
/* Runs the parser and the detect/config state machine; never blocks */
void gps_poll(void);
/* Sends a complete UBX frame from the host straight to the receiver */
void gps_send_raw(const uint8_t *data, size_t len);

int gps_ok(void);
int gps_configured(void);
uint32_t gps_baud(void);
uint32_t gps_frames(void);
uint32_t gps_errors(void);
