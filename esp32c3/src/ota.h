#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

/* One update at a time, written in order; used by the link and by HTTP */
esp_err_t ota_begin(uint32_t size);
esp_err_t ota_write(uint32_t offset, const uint8_t *data, size_t len);
esp_err_t ota_end(void);
void ota_abort(void);

/* Marks a freshly updated image good once it has run for a while */
void ota_confirm_later(void);
