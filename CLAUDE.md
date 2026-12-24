# Puck

Roof-mounted GNSS/IMU/baro puck for mobile DF (Dragon Labs CR-8). See README.md.

- JavaScript (`web/`): always use the `/implement-js` skill.
- STM32 firmware: `stm32/`, PlatformIO + libopencm3, two envs: `bootloader` (sector 0) and the application at 0x08008000 (`src/layout.h`). Update over WiFi: `tools/puck.py --udp <ip> stm32-ota <app.bin>`; USB DFU only for first install/recovery.
- C3 firmware: `esp32c3/`, ESP-IDF via PlatformIO; build with `uv tool run --python 3.12 --from platformio pio run` (PIO's ESP-IDF rejects Python 3.14).
- Wire protocol: `proto/puck_proto.h`, mirrored in `web/src/utils/protocol` and `tools/puck.py`. Keep all three in sync.
- Dashboard: `cd web && yarn build` writes `esp32c3/www/index.html.gz`; `yarn web` runs the USB bridge on :8420.
- I2C1: always recover with `i2c1_recover()` (bus clocks + STOP + RCC reset of I2C1); the F4 I2C latches BUSY otherwise (1 in 5 boots lost the baro before this).
- Never call `usb_poll()` (or anything that does) from USB callbacks: libopencm3's poll is not re-entrant. Defer to the main loop.
- `ref/` holds local reference material (Betaflight, ArduPilot hwdef, qrp, flash backups) and is not committed.

## Where we left off (2026-12-24, evening)

- Assembled and working in the first printed case: STM32 fw 5 (NAV-SAT at 1 Hz), C3 fw 5 (WS desync fix, 17 dBm in client mode), dashboard with the satellites panel. Puck on WiFi as 10.69.2.78.
- C3 first flash: UART0 on the `T`/`R` pads, BOOT (pin 15) and EN (pin 7) by pogo pins on the package pins' solder fillets, with the Glasgow on the lab host (nemanjan00@10.69.1.91); see README. All later updates of both chips are OTA. Stock C3 image: `ref/c3_stock_backup.bin`.
- Soak test running overnight (`tools/soak.py`, logs in `logs/`, ends ~09:00 2026-12-25); review it before the case swap.
- Case: reprint of the base with `BAY_MARGIN` 4.0 (3 mm taller bay); FC mounted with self-tapping screws.
- GNSS signal weak indoors (C/N0 under 31, jamInd low, so not self-interference); needs an open-sky check. Battery tile shows VBAT (~5.3 V back-fed from the 5 V rail), not the cell.
