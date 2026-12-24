#pragma once

#include <stdint.h>
#include <stddef.h>

typedef enum {
	UART_GPS,
	UART_C3,
	UART_COUNT,
} uart_id_t;

void uart_init(uart_id_t id, uint32_t baud);
void uart_set_baud(uart_id_t id, uint32_t baud);

/* Queues bytes for TX; returns how many fit */
size_t uart_write(uart_id_t id, const uint8_t *data, size_t len);
size_t uart_tx_free(uart_id_t id);
int uart_tx_idle(uart_id_t id);

/* Pops one received byte; t receives the low 32 bits of its arrival time in us */
int uart_read(uart_id_t id, uint8_t *b, uint32_t *t);

uint32_t uart_overruns(uart_id_t id);
