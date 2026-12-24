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

## Where we left off (2026-12-24)

- STM32 firmware runs on the board (IMU, baro, status, USB, DFU reboot, watchdog). GNSS (Matek M10Q-5883) not soldered yet.
- Onboard ESP32-C3 flashed with our firmware (2026-12-24) via its UART0 test pads (`T`=GPIO21, `R`=GPIO20): BOOT = package pin 15 held low by the Glasgow on the lab host (nemanjan00@10.69.1.91, tools in `~/.local/share/gw-venv`, esptool in `/tmp/esp-venv`), reset = pin 7 shorted to GND by hand. AP `puck-89bd`; STM32 link on GPIO5/3 works both ways. Stock image backed up: `ref/c3_stock_backup.bin`. Further C3 updates: OTA (dashboard button or `curl /ota`). The STM32's PB11 reset of the C3 is unreliable; reset by pin 7 or USB replug.
- Glasgow CLI was reinstalled with pipx on uv's Python 3.13 (the old venv broke when system Python became 3.14); the venv's old `uart.bin` is backed up at `~/glasgow-uart.bin.bak`.
- Case (`case/`): all parts measured except the insert OD (assumed 5 mm). Next: print `puck_case_fittest_rim` + `puck_case_lid`. FC USB stays inside (take it apart to flash the STM32); BMS USB-C is the only port.
