#pragma once

#include <stddef.h>
#include <stdint.h>

void net_init(void);

/* Sends one frame to every UDP client, and queues it for WebSocket clients */
void net_broadcast(const uint8_t *frame, size_t len);

/* Frame handling shared by UDP and WebSocket input */
void net_handle_input(const uint8_t *data, size_t len);

uint8_t net_wifi_mode(void);
/* 1 when the AP is up, or the client has an IP */
int net_up(void);
/* Times the client lost its IP, and the last disconnect reason (wifi_err_reason_t) */
uint32_t net_disconnects(void);
uint8_t net_last_disc_reason(void);
uint32_t net_ip(void);
int8_t net_rssi(void);
uint8_t net_clients(void);
uint32_t net_udp_tx(void);
uint32_t net_udp_drops(void);
uint32_t net_udp_rx(void);

/*
 * Scans for networks (blocks ~2-3 s; in AP mode switches to AP+STA for it)
 * and writes a PUCK_MSG_C3_SCAN payload into out. Returns its length.
 */
size_t net_scan(uint8_t *out, size_t max);

/* Stores STA/AP choice in NVS; applied on the next boot */
int net_save_wifi(uint8_t mode, const char *ssid, const char *pass);
