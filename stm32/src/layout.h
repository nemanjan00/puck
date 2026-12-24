/*
 * STM32F405 flash layout with our UART bootloader:
 *
 *   sector 0     0x08000000  16K  bootloader
 *   sector 1     0x08004000  16K  reserved
 *   sectors 2-5  0x08008000 224K  application (ld/app.ld)
 *   sector 6     0x08040000 128K  staging: header + new image
 *
 * An update is written to staging and checked (CRC-32) first; only then does
 * the bootloader copy it over the application, vector table last, so an
 * interrupted copy leaves no bootable half-image and is simply redone.
 */
#pragma once

#include <stdint.h>

#define BL_BASE 0x08000000u
#define APP_BASE 0x08008000u
#define APP_SIZE (224u * 1024u)
#define APP_FIRST_SECTOR 2
#define APP_LAST_SECTOR 5

#define STAGE_BASE 0x08040000u
#define STAGE_SECTOR 6
#define STAGE_SIZE (128u * 1024u)
#define STAGE_HDR_SIZE 16u
#define STAGE_IMAGE (STAGE_BASE + STAGE_HDR_SIZE)
#define IMAGE_MAX (STAGE_SIZE - STAGE_HDR_SIZE)

#define STAGE_MAGIC 0x53544731u /* "STG1" */
#define STAGE_NOT_APPLIED 0xFFFFFFFFu

typedef struct {
	uint32_t magic; /* written last: the header is only valid once the image checked out */
	uint32_t len;
	uint32_t crc;
	uint32_t applied; /* programmed to 0 once copied over the application */
} stage_hdr_t;

/* RTC backup register asking the bootloader to stay in update mode */
#define BKP_BL_REQUEST 4
#define BL_REQUEST_MAGIC 0xB007104Du
