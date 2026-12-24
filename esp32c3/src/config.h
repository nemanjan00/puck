#pragma once

#define FW_VERSION 2

/*
 * UART to the STM32 (its UART4: PA0 TX, PA1 RX). On the F405 V4 these go to
 * C3 GPIO5 (RX) and GPIO3 (TX); confirm on the Mini before relying on it.
 */
#define LINK_UART UART_NUM_1
#define LINK_RX_PIN 5
#define LINK_TX_PIN 3

/* Default access point; STA credentials are set at runtime and kept in NVS */
#define AP_SSID_PREFIX "puck-"
#define AP_PASS "puckpuck"
#define AP_CHANNEL 6
#define STA_TIMEOUT_MS 15000

/* A UDP client is dropped after this long without sending us anything */
#define CLIENT_TIMEOUT_MS 5000
#define MAX_UDP_CLIENTS 4

/*
 * Max TX power in 0.25 dBm steps. The laptop is a metre or two away, and
 * lower power means lower current peaks for a small boost converter.
 * 44 = 11 dBm (full power is 80 = 20 dBm).
 */
#define WIFI_MAX_TX_POWER_QDBM 44

/*
 * UDP frames are collected for this long and sent as one datagram: ~4x fewer
 * transmissions than one frame per datagram, for 10 ms of added latency.
 * Every frame carries its own timestamp, so this does not affect timing.
 * 0 sends every frame on its own.
 */
#define UDP_BATCH_MS 10
#define UDP_BATCH_MAX 1400

/* WebSocket frames are batched for this long to keep packet rate sane */
#define WS_BATCH_MS 20
#define WS_BATCH_MAX 4096

/* New firmware is marked good after running this long */
#define OTA_CONFIRM_MS 10000
