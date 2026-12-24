#pragma once

#include <stddef.h>
#include <stdint.h>

void link_init(void);
/* Sends a complete frame to the STM32 */
void link_write(const uint8_t *frame, size_t len);
/* Builds and sends a frame from the C3 to the STM32 (relayed to USB) */
void link_send(uint8_t type, const void *payload, uint16_t len);

uint32_t link_rx_frames(void);
uint32_t link_rx_errors(void);
