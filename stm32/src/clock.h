#pragma once

#include <stdint.h>

/* 1 MHz free-running timebase on TIM2, extended to 64 bit */
void clock_init(void);
uint64_t time_us(void);
uint32_t time_us32(void);
/* Rebuild a full timestamp from a recent 32-bit one */
uint64_t time_extend(uint32_t t);
void delay_us(uint32_t us);

static inline void delay_ms(uint32_t ms)
{
	delay_us(ms * 1000);
}
