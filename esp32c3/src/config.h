#pragma once

#define FW_VERSION 10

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
/* Client mode: restart when the network stays gone this long */
#define STA_LOST_RESTART_S 120

/* A UDP client is dropped after this long without sending us anything */
#define CLIENT_TIMEOUT_MS 5000
#define MAX_UDP_CLIENTS 4

/*
 * Max TX power in 0.25 dBm steps (80 = 20 dBm, the maximum). Own AP: the
 * laptop or phone is a metre away, so keep it low (smaller current peaks
 * for a small boost converter). Client mode: the router may be rooms away
 * and our data is uplink, so more.
 */
#define WIFI_TX_POWER_AP_QDBM 44 /* 11 dBm */
#define WIFI_TX_POWER_STA_QDBM 68 /* 17 dBm */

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
/* The dashboard plots at 10 Hz: pass 1 in N IMU frames to WebSocket clients
 * (UDP keeps all of them). 4 = 50 Hz, ~70% less WebSocket traffic. */
#define WS_IMU_DIV 4

/* New firmware is marked good after running this long */
/* gpsd-compatible server (dlcr_rdf "GPSD Server", cgps, ...) */
#define GPSD_PORT 2947
#define GPSD_MAX_CLIENTS 4

#define OTA_CONFIRM_MS 10000
/* A new image is confirmed only once it has also heard from the STM32 and has
 * WiFi up (own AP, or an IP from the router); without both by this time it
 * rolls back */
#define OTA_VERIFY_TIMEOUT_MS 60000
/* Consecutive receive timeouts (5 s each) before an upload is abandoned */
#define OTA_RECV_TIMEOUTS 3
