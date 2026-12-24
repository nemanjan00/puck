#pragma once

#include <stddef.h>
#include <stdint.h>

/* HTTP on port 80: / (dashboard), /status, POST /ota, /ws (binary puck frames) */
void web_init(void);
/* Queues a frame for WebSocket clients; sent in batches every WS_BATCH_MS */
void web_queue(const uint8_t *frame, size_t len);
uint8_t web_clients(void);
uint32_t web_drops(void);
