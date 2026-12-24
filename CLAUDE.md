# Puck

Roof-mounted GNSS/IMU/baro puck for mobile DF (Dragon Labs CR-8). See README.md.

- JavaScript (`web/`): always use the `/implement-js` skill.
- STM32 firmware: `stm32/`, PlatformIO + libopencm3. Flash: `tools/puck.py --usb /dev/ttyACM1 dfu`, then `pio run -t upload`.
- C3 firmware: `esp32c3/`, ESP-IDF via PlatformIO; build with `uv tool run --python 3.12 --from platformio pio run` (PIO's ESP-IDF rejects Python 3.14).
- Wire protocol: `proto/puck_proto.h`, mirrored in `web/src/utils/protocol` and `tools/puck.py`. Keep all three in sync.
- Dashboard: `cd web && yarn build` writes `esp32c3/www/index.html.gz`; `yarn web` runs the USB bridge on :8420.
- Never call `usb_poll()` (or anything that does) from USB callbacks: libopencm3's poll is not re-entrant. Defer to the main loop.
- `ref/` holds local reference material (Betaflight, ArduPilot hwdef, qrp, flash backups) and is not committed.
