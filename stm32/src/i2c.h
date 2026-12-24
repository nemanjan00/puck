#pragma once

#include <stdint.h>

/* Blocking, with a timeout per step; returns 1 on success */
void i2c1_init(void);
/* Full recovery: free a stuck bus and reset the peripheral */
void i2c1_recover(void);
int i2c1_xfer(uint8_t addr, uint8_t reg, const uint8_t *w, uint8_t wn, uint8_t *r, uint8_t rn);
int i2c1_write(uint8_t addr, uint8_t reg, uint8_t val);
int i2c1_read(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n);
