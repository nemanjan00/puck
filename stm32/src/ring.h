#pragma once

#include <stdint.h>

/* Single producer, single consumer byte ring. Size must be a power of two. */
typedef struct {
	uint8_t *buf;
	uint32_t mask;
	volatile uint32_t head; /* written by producer */
	volatile uint32_t tail; /* written by consumer */
} ring_t;

#define RING_INIT(storage) {(storage), sizeof(storage) - 1, 0, 0}

static inline uint32_t ring_used(const ring_t *r)
{
	return r->head - r->tail;
}

static inline uint32_t ring_free(const ring_t *r)
{
	return r->mask + 1 - ring_used(r);
}

static inline int ring_put(ring_t *r, uint8_t b)
{
	if (ring_free(r) == 0)
		return 0;
	r->buf[r->head & r->mask] = b;
	__asm__ volatile("" ::: "memory");
	r->head++;
	return 1;
}

static inline int ring_get(ring_t *r, uint8_t *b)
{
	if (ring_used(r) == 0)
		return 0;
	*b = r->buf[r->tail & r->mask];
	__asm__ volatile("" ::: "memory");
	r->tail++;
	return 1;
}
