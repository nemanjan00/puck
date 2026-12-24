# Puck

Roof-mounted GNSS/IMU/baro puck for mobile DF (Dragon Labs CR-8). See README.md.

- JavaScript (`web/`): always use the `/implement-js` skill.
- STM32 firmware: `stm32/`, PlatformIO + libopencm3. Flash: `tools/puck.py --usb /dev/ttyACM1 dfu`, then `pio run -t upload`.
- C3 firmware: `esp32c3/`, ESP-IDF via PlatformIO; build with `uv tool run --python 3.12 --from platformio pio run` (PIO's ESP-IDF rejects Python 3.14).
- Wire protocol: `proto/puck_proto.h`, mirrored in `web/src/utils/protocol` and `tools/puck.py`. Keep all three in sync.
- Dashboard: `cd web && yarn build` writes `esp32c3/www/index.html.gz`; `yarn web` runs the USB bridge on :8420.
- Never call `usb_poll()` (or anything that does) from USB callbacks: libopencm3's poll is not re-entrant. Defer to the main loop.
- `ref/` holds local reference material (Betaflight, ArduPilot hwdef, qrp, flash backups) and is not committed.

## Where we left off (2026-12-24)

- STM32 firmware runs on the board (IMU, baro, status, USB, DFU reboot, watchdog). GNSS (Matek M10Q-5883) not soldered yet.
- Onboard ESP32-C3 still on SpeedyBee stock firmware; ours is built but never flashed. UART4 does not reach its ROM bootloader, no STM32 pin reaches GPIO9.
- C3 first flash plan: owner solders the 7 C3 test points (two gold `T`/`R` pads by pins 25-28 on top, GPIO9 suspect on the bottom under pin 15, others unknown) to Glasgow port A pins A0-A6 + FC `G` to Glasgow GND. Steps: (1) `glasgow run analyzer` while the STM32 resets/power-cycles the C3 to identify TX/EN/3V3/BOOT/USB; (2) UART on port B, BOOT held low on port A via `control-gpio`, check for `boot:...DOWNLOAD`; (3) esptool on the Glasgow pty with `--before no-reset --after no-reset` (reset via STM32 `esp-reset`): security check, full backup, flash.
- Glasgow CLI was reinstalled with pipx on uv's Python 3.13 (the old venv broke when system Python became 3.14); the venv's old `uart.bin` is backed up at `~/glasgow-uart.bin.bak`.
- Case (`case/`): all parts measured except the insert OD (assumed 5 mm). Next: print `puck_case_fittest_rim` + `puck_case_lid`. FC USB stays inside (take it apart to flash the STM32); BMS USB-C is the only port.
