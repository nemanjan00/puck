/*
 * SpeedyBee F405 Mini pin map, taken from the Betaflight target
 * (configs/SPBE/SPEEDYBEEF405MINI) and the ArduPilot hwdef.
 */
#pragma once

#include <libopencm3/stm32/gpio.h>

#define FW_VERSION 7

/* Heading/attitude output rate */
#define ATT_HZ 20

/* Status LED, active low */
#define LED_PORT GPIOC
#define LED_PIN GPIO13

/* ICM-42688P on SPI1, data-ready on PC4 */
#define IMU_SPI SPI1
#define IMU_SCK_PORT GPIOA
#define IMU_SCK_PIN GPIO5
#define IMU_MISO_PIN GPIO6
#define IMU_MOSI_PIN GPIO7
#define IMU_CS_PORT GPIOA
#define IMU_CS_PIN GPIO4
#define IMU_INT_PORT GPIOC
#define IMU_INT_PIN GPIO4

/* GNSS on USART6: T6 = PC6, R6 = PC7 */
#define GPS_USART USART6
#define GPS_PORT GPIOC
#define GPS_TX_PIN GPIO6
#define GPS_RX_PIN GPIO7

/* Onboard ESP32-C3 on UART4: PA0 = STM32 TX, PA1 = STM32 RX */
#define C3_UART UART4
#define C3_PORT GPIOA
#define C3_TX_PIN GPIO0
#define C3_RX_PIN GPIO1

/* PINIO1: Betaflight uses it to switch the C3 off while armed. High = C3 runs. */
#define C3_EN_PORT GPIOB
#define C3_EN_PIN GPIO11

/* Optional GNSS PPS on the R2 pad (PA3) */
#define PPS_PORT GPIOA
#define PPS_PIN GPIO3

/* Battery voltage divider on PC0 = ADC123_IN10, 1:11 (ArduPilot BATT_VOLT_MULT) */
#define VBAT_PORT GPIOC
#define VBAT_PIN GPIO0
#define VBAT_ADC_CH 10
#define VBAT_SCALE_X100 1100
