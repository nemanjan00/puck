#include "uart.h"

#include <libopencm3/cm3/nvic.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/usart.h>

#include "board.h"
#include "clock.h"
#include "ring.h"

#define RX_SIZE 2048
#define TX_SIZE 4096

typedef struct {
	uint32_t usart;
	uint8_t rx_buf[RX_SIZE];
	uint32_t rx_t[RX_SIZE];
	uint8_t tx_buf[TX_SIZE];
	ring_t rx;
	ring_t tx;
	volatile uint32_t overruns;
} uart_t;

static uart_t uarts[UART_COUNT];

void uart_init(uart_id_t id, uint32_t baud)
{
	uart_t *u = &uarts[id];
	u->rx = (ring_t)RING_INIT(u->rx_buf);
	u->tx = (ring_t)RING_INIT(u->tx_buf);

	uint8_t irq;
	if (id == UART_GPS) {
		u->usart = GPS_USART;
		rcc_periph_clock_enable(RCC_USART6);
		gpio_mode_setup(GPS_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPS_TX_PIN | GPS_RX_PIN);
		gpio_set_af(GPS_PORT, GPIO_AF8, GPS_TX_PIN | GPS_RX_PIN);
		irq = NVIC_USART6_IRQ;
	} else {
		u->usart = C3_UART;
		rcc_periph_clock_enable(RCC_UART4);
		gpio_mode_setup(C3_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, C3_TX_PIN | C3_RX_PIN);
		gpio_set_af(C3_PORT, GPIO_AF8, C3_TX_PIN | C3_RX_PIN);
		irq = NVIC_UART4_IRQ;
	}

	usart_set_baudrate(u->usart, baud);
	usart_set_databits(u->usart, 8);
	usart_set_stopbits(u->usart, USART_STOPBITS_1);
	usart_set_parity(u->usart, USART_PARITY_NONE);
	usart_set_flow_control(u->usart, USART_FLOWCONTROL_NONE);
	usart_set_mode(u->usart, USART_MODE_TX_RX);
	usart_enable_rx_interrupt(u->usart);
	usart_enable(u->usart);

	/* Above the IMU (2) so a 1 Mbaud stream never overruns */
	nvic_set_priority(irq, 1 << 4);
	nvic_enable_irq(irq);
}

void uart_set_baud(uart_id_t id, uint32_t baud)
{
	uart_t *u = &uarts[id];
	while (!uart_tx_idle(id))
		;
	usart_disable(u->usart);
	usart_set_baudrate(u->usart, baud);
	usart_enable(u->usart);
}

size_t uart_write(uart_id_t id, const uint8_t *data, size_t len)
{
	uart_t *u = &uarts[id];
	size_t n = 0;
	while (n < len && ring_put(&u->tx, data[n]))
		n++;
	if (n)
		usart_enable_tx_interrupt(u->usart);
	return n;
}

size_t uart_tx_free(uart_id_t id)
{
	return ring_free(&uarts[id].tx);
}

int uart_tx_idle(uart_id_t id)
{
	uart_t *u = &uarts[id];
	return ring_used(&u->tx) == 0 && (USART_SR(u->usart) & USART_SR_TC);
}

int uart_read(uart_id_t id, uint8_t *b, uint32_t *t)
{
	uart_t *u = &uarts[id];
	if (ring_used(&u->rx) == 0)
		return 0;
	uint32_t i = u->rx.tail & u->rx.mask;
	if (t)
		*t = u->rx_t[i];
	return ring_get(&u->rx, b);
}

uint32_t uart_overruns(uart_id_t id)
{
	return uarts[id].overruns;
}

static void uart_irq(uart_t *u)
{
	uint32_t sr = USART_SR(u->usart);

	if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
		/* Reading DR after SR also clears ORE/FE/NE */
		uint8_t b = (uint8_t)USART_DR(u->usart);
		if (sr & USART_SR_ORE)
			u->overruns++;
		uint32_t i = u->rx.head & u->rx.mask;
		u->rx_t[i] = time_us32();
		if (!ring_put(&u->rx, b))
			u->overruns++;
	}

	if ((USART_CR1(u->usart) & USART_CR1_TXEIE) && (sr & USART_SR_TXE)) {
		uint8_t b;
		if (ring_get(&u->tx, &b))
			USART_DR(u->usart) = b;
		else
			usart_disable_tx_interrupt(u->usart);
	}
}

void usart6_isr(void)
{
	uart_irq(&uarts[UART_GPS]);
}

void uart4_isr(void)
{
	uart_irq(&uarts[UART_C3]);
}
