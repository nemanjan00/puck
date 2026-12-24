#pragma once

#include <stdint.h>
#include <stddef.h>

void usb_init(void);
/* Call often from the main loop: services the USB core and flushes TX */
void usb_poll(void);

/* Queues bytes for the host; returns how many fit */
size_t usb_write(const uint8_t *data, size_t len);
size_t usb_tx_free(void);
int usb_read(uint8_t *b);

int usb_configured(void);
int usb_dtr(void);
int usb_rts(void);
uint32_t usb_baud(void);

/* Implemented by the application */
void usb_on_line_coding(uint32_t baud);
void usb_on_control_line(int dtr, int rts);
