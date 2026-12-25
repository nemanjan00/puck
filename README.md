# Puck

![The assembled puck: charging port and power switch on the side](docs/photos/assembled.jpg)

A battery-powered, magnet-mounted roof puck that streams **GNSS, IMU and
barometer** data from a car to a laptop over WiFi with accurate timestamps.
It provides vehicle position and heading for mobile radio direction finding
with a [Dragon Labs CR-8](https://www.crowdsupply.com/dragon-labs/cr-8)
coherent receiver, where every degree of heading error is a degree of bearing
error.

It is built from off-the-shelf drone parts:

| Part | Role |
| --- | --- |
| SpeedyBee F405 Mini flight controller | STM32F405 + ICM-42688P IMU + DPS310 barometer + onboard ESP32-C3 |
| Matek M10Q-5883 (u-blox SAM-M10Q + QMC5883L compass) | Position and velocity, 10 Hz; compass streamed raw for logging (not used for heading) |
| Battery + 5 V supply | See [Power](#power) |

Both microcontrollers run custom firmware from this repo; Betaflight and
ArduPilot are not used.

```
 M10 GNSS ──UART6──┐
 ICM-42688P ─SPI1──┤ STM32F405 ──UART4 1 Mbaud──> ESP32-C3 ──WiFi──> laptop
 DPS310 ─────I2C1──┘     │                        (UDP 4210, WebSocket /ws, dashboard)
                         └──USB CDC──> laptop (same stream, C3 bridge, DFU)
```

## Status

| Part | State |
| --- | --- |
| STM32 firmware | fw 5, running in the assembled puck. IMU (1 kHz, no gaps), barometer, compass, GNSS, status, time sync, USB, watchdog and fault capture verified. Updates over WiFi through its bootloader. |
| GNSS | Working: M10 found and configured at every boot (230400 baud, 10 Hz NAV-PVT, NAV-SAT once a second); first 3D fix 2026-12-24 (indoors, weak signal; open-sky test pending). |
| PPS | Code written, needs the PPS wire to R2. |
| ESP32-C3 firmware | fw 5. WiFi client with AP fallback, UDP + WebSocket streams, dashboard, OTA with rollback (all verified). |
| Dashboard | Served by the puck; also through the laptop USB bridge. |
| Case | First print assembled and closed, everything works inside (WiFi through the lid about -60 to -75 dBm). Next print: base with a 3 mm taller battery bay. |
| Soak test | First overnight run 2026-12-24 (`tools/soak.py`). |
| CR-8 integration | The puck serves gpsd (TCP 2947), which dlcr_rdf's Mapping tab reads. Next: bearings on its map, heading fusion. |

## Build

About 6 hours from idea to an assembled, programmed puck (2026-12-24):
firmware for both chips, dashboard, printed case, streaming over WiFi.

| | |
| --- | --- |
| ![Parts: SpeedyBee F405 Mini, Matek M10Q-5883, step-up](docs/photos/parts.jpg) | ![First flash of the ESP32-C3 with pogo pins on its package pins, under the microscope](docs/photos/c3-flashing.jpg) |
| Parts: SpeedyBee F405 Mini, Matek M10Q-5883 GNSS, step-up, wiring | First flash of the onboard ESP32-C3: pogo pins on the package pins (Glasgow) |
| ![Electronics laid out: FC, GNSS, tray with the charger, step-up, switch, battery](docs/photos/electronics.jpg) | ![The same, powered: GNSS module running](docs/photos/electronics-gps.jpg) |
| Before packing: FC, GNSS, tray with the HW-373 charger, step-up, switch, battery | Powered on battery, GNSS module running |

## Why this split

- **The STM32 owns timing.** Every sample is stamped with a 1 MHz hardware
  timer at the moment it arrives: IMU data-ready interrupt, first byte of each
  UBX message, PPS edge. WiFi jitter then only changes when data arrives on
  the laptop, never what time it describes.
- **The C3 is a dumb pipe.** It does not parse sensor data, so it cannot add
  timing error. It only moves frames between UART and the network.
- **The laptop does the fusion.** Raw, timestamped data can be replayed and
  re-filtered later. Heading comes from GNSS course plus gyro, not from a
  magnetometer, which is unusable next to mounting magnets and a steel roof.

## Data

All data travels as framed binary messages defined in
[`proto/puck_proto.h`](proto/puck_proto.h), mirrored in
[`web/src/utils/protocol`](web/src/utils/protocol) and
[`tools/puck.py`](tools/puck.py):

```
A5 5A | len u16 | type u8 | seq u8 | payload | crc16 (CCITT-FALSE over len..payload)
```

Little endian. Every transport carries whole frames back to back: UDP
datagrams are batched every 10 ms (at most 1400 bytes), WebSocket messages
every 20 ms, USB is a plain stream. WebSocket clients get every 4th IMU
frame (50 Hz, plenty for the dashboard; `WS_IMU_DIV`), UDP and USB get all of
them. Batching only delays delivery; each frame
keeps its own timestamp.

### Messages

| Type | Message | Rate | Content |
| --- | --- | --- | --- |
| 0x01 | IMU | 200 Hz (configurable) | Mean of 1 kHz samples: gyro rad/s, accel m/s², temperature, timestamp of last sample, window length |
| 0x0A | ATT | 20 Hz | Vehicle heading (gyro + GNSS), its accuracy and source, pitch, roll, turn rate, gyro bias, standing still |
| 0x02 | UBX | 10 Hz NAV-PVT, 1 Hz NAV-SAT, plus anything else enabled | Raw u-blox message with the arrival time of its first byte |
| 0x03 | PPS | 1 Hz | Timestamp of the PPS edge (needs the PPS wire) |
| 0x04 | STATUS | 1 Hz | Health flags, counters, battery, reset cause, last fault, watchdog step |
| 0x05 | TIMESYNC | on request | Host timestamp echoed with device time |
| 0x07 | ACK | on command | Command and result |
| 0x08 | BARO | 16 Hz | Pressure Pa, temperature °C |
| 0x09 | MAG | 50 Hz | GPS module's QMC5883L compass: field µT in the chip's axes, uncalibrated, clip flag (only when connected) |
| 0x40 | C3_STATUS | 1 Hz | WiFi mode, IP, RSSI, link and UDP counters |
| 0x41 | C3_ACK | on command | Command and result |
| 0x43 | C3_SCAN | on request | Visible networks: RSSI, channel, security, SSID |

### Commands

| Type | Command | Handled by | Payload |
| --- | --- | --- | --- |
| 0x80 | TIMESYNC | STM32 | host time u64 |
| 0x81 | IMU_RATE | STM32 | Hz u16 (divisor of 1000) |
| 0x82 | GPS_UBX | STM32 | raw UBX frame, passed to the receiver |
| 0x83 | REBOOT | STM32 | 0 normal, 1 DFU |
| 0x84 | ESP_BRIDGE | STM32 | baud u32; USB becomes a raw C3 bridge until reset |
| 0x85 | ESP_EN | STM32 | 0 off, 1 on, 2 reset pulse |
| 0x86-0x88 | STM_BEGIN / DATA / END | STM32 bootloader | size + crc32; offset + bytes; none (the application answers BEGIN by rebooting into the bootloader) |
| 0xC0 | PING | C3 | |
| 0xC1-0xC3 | OTA_BEGIN / DATA / END | C3 | size; offset + data; none |
| 0xC4 | REBOOT | C3 | |
| 0xC5 | WIFI | C3 | mode (1 AP, 2 client), ssid\0, password\0 |
| 0xC6 | DOWNLOAD | C3 | reboot into the ROM serial bootloader |
| 0xC7 | SCAN | C3 | |

Commands for the C3 can be sent over WiFi or over the STM32's USB port, which
relays them.

IMU values are in the **sensor frame** of the ICM-42688P. To the board frame
(x toward the ▲ arrow on the FC, y left, z up): **forward = -sensor.y,
left = sensor.x, up = sensor.z** (Betaflight's CW270 alignment, checked by
tilting the board; `web/src/utils/attitude`). The board-to-car rotation is
estimated on the laptop.

### Timing on the laptop

1. Send TIMESYNC a few times per second and keep the sample with the lowest
   round-trip time; it gives the offset between laptop clock and device clock.
2. Convert every timestamp to laptop time with that offset.
3. Interpolate the pose to the middle of each DF integration window.

### GPS time

The device clock is tied to UTC through the GNSS: with the PPS wire, the PPS
edge marks the exact second (microseconds); without it, the NAV-PVT arrival
time is used, which trails the real epoch by the receiver's output latency
(tens of ms). Combined with the time sync, the dashboard shows how far the
laptop clock is from GPS time. Disciplining the laptop clock from it (feeding
chrony from the bridge) is planned.

## Hardware notes

Pins come from the Betaflight target, the ArduPilot hwdef and the SpeedyBee
manual for this board.

| Function | STM32 pins | Board pads |
| --- | --- | --- |
| GNSS UART | USART6 PC6 TX / PC7 RX | T6 / R6 |
| GNSS power | | 4V5 / G (powered from USB too) |
| GNSS PPS (optional) | PA3 | R2 |
| C3 link | UART4 PA0 TX / PA1 RX | internal |
| C3 enable | PB11 (high = on) | internal |
| IMU | SPI1, CS PA4, INT PC4 | internal |
| Barometer | I2C1 PB8/PB9, 0x76 | internal |
| Compass (GPS module) | I2C1, QMC5883L 0x0D | DA / CL |
| Battery sense | PC0, 1:11 divider | VBAT |
| Status LED | PC13 | blue LED |

The Matek M10Q-5883 goes on the `4V5 G T6 R6` pads on the bottom-left edge:
module `5V` to `4V5`, `G` to `G`, `TX` to `R6`, `RX` to `T6`, and its compass
`SDA` to `DA`, `SCL` to `CL` (I2C1, shared with the barometer). The compass
data is streamed raw for logging; it sits near the mounting magnets and the
battery, so heading comes from GNSS course plus gyro, not from it. The module ships at 9600 baud with NMEA; the firmware
finds it and reconfigures it at every boot (230400 baud, UBX only, 10 Hz,
GPS + Galileo, automotive dynamic model).

The module has no PPS pad: the SAM-M10Q timepulse only drives its green PPS
LED. Tapping that signal into R2 gives exact GPS time, but check on the
module that it is a clean 3.3 V signal first.

LEDs: red is power, green is the C3's Bluetooth status in the stock C3
firmware, blue is driven by this firmware: a short blink once per second when
GNSS data is flowing, fast blink when not, solid in C3 bridge mode.

### Power

The board's onboard regulators need a 3S-6S input, or 5 V on a 5 V pad / USB.
The puck runs from one Li-ion cell:

```
cell ─ B+/B− ─> TP4056 + DW01 (HW-373) ─ OUT+ ─> switch ─> 5 V step-up ─> 5V pad + G
                       └─ USB-C charging (works with the switch off)
```

- The step-up must handle the C3's WiFi peaks (about 450 mA total at 5 V).
  A 600 mA fixed 5 V module works with 1000 µF / 10 V across its output next
  to the board; a 2 A MT3608 has more margin (set it to 5.0-5.1 V before
  connecting).
- Do not connect the cell to VBAT. The battery reading then shows about
  5.3 V: the 5 V rail feeding back into VBAT through the board, not the cell.
  A 2:1 divider from the cell to a spare ADC pad would give the real cell
  voltage (not done yet).
- Expected draw is roughly 180-210 mA at 5 V, about 1.1 W from the cell:
  about 6 h from 2000 mAh, 8-10 h from a 3000-3500 mAh 18650 (estimates,
  not measured yet).
- To keep current peaks low, the STM32 runs at 84 MHz, the C3 limits its TX
  power (11 dBm as an access point, 17 dBm as a client of a router that may
  be further away; `esp32c3/src/config.h`) and batches UDP frames. 17 dBm
  caused no brownouts on the 600 mA step-up.

### Mounting

The case is in [`case/`](case/): a round puck in three prints (base,
tray, lid), parametric build123d, with fit checks.

Put it at the centre of the roof with a clear sky view. Mount it rigidly,
since any rocking goes straight into the IMU. Keep it well away from the DF
array, or in its exact centre. Use ASA, not PLA, for the enclosure, and add
a tether.

## Building and flashing

Host tools need Python 3 with `pyserial`.

### STM32 (PlatformIO + libopencm3)

Two images (layout in `stm32/src/layout.h`): a small UART bootloader in flash
sector 0 and the application at 0x08008000. The bootloader updates the
application over UART4, i.e. **over the network through the C3**:

```sh
pio run -d stm32                                # builds both
tools/puck.py --udp <puck-ip> stm32-ota stm32/.pio/build/speedybee_f405_mini/firmware.bin
```

The ~18 KB application goes over in about 2 s. The application hands over to
the bootloader on `STM_BEGIN`; the image is written to a staging sector and
CRC-checked before it is copied over the application (vector table last, so
an interrupted copy is simply redone at the next start). The C3 keeps running
throughout.

First install, or recovery if the application and bootloader are both gone
(hold BOOT while plugging in USB, or `tools/puck.py --usb ... dfu`):

```sh
dfu-util -a 0 -s 0x08000000 -D stm32/.pio/build/bootloader/firmware.bin
dfu-util -a 0 -s 0x08008000:leave -D stm32/.pio/build/speedybee_f405_mini/firmware.bin
```

### ESP32-C3 (PlatformIO + ESP-IDF)

ESP-IDF in PlatformIO needs Python 3.10-3.13:

```sh
cd esp32c3
uv tool run --python 3.12 --from platformio pio run
```

**First flash** (done once, 2026-12-24) goes through the C3's UART0 on its
marked `T`/`R` pads, with BOOT and EN reached by **pogo pins pressed on the
solder fillets of the ESP32-C3 package pins** (no test points for them); the STM32 link is on its application UART (GPIO5/GPIO3), no STM32 pin
reaches GPIO9, and the STM32's PB11 did not reset the C3 reliably. What
worked on this board:

| C3 signal | Where | Used as |
| --- | --- | --- |
| U0TXD (GPIO21) | gold pad `T` by the chip (top) | adapter RX |
| U0RXD (GPIO20) | gold pad `R` | adapter TX |
| GPIO9 (BOOT) | package pin 15, pogo pin on its solder fillet | held low during the reset (Glasgow) |
| CHIP_EN (RST) | package pin 7, pogo pin on its solder fillet | shorted to GND by hand for the reset |

The ROM banner on `T` at 115200 tells the boot mode: `boot:0xf
(SPI_FAST_FLASH_BOOT)` is normal, `boot:0x7 (DOWNLOAD...)` is download mode.
Secure boot and flash encryption are off (checked). Done with a Glasgow
(`uart` + `control-gpio` holding BOOT low) and esptool on its pty with
`--before no-reset --after no-reset`; any 3.3 V USB-serial adapter works the
same way. Back up first:

```sh
esptool --chip esp32c3 -p <port> --before no-reset --after no-reset read-flash 0 ALL c3_stock.bin
esptool --chip esp32c3 -p <port> --before no-reset --after no-reset write-flash \
    0x0 bootloader.bin 0x8000 partitions.bin 0xf000 ota_data_initial.bin 0x20000 firmware.bin
```

The stock SpeedyBee image is in `ref/c3_stock_backup.bin` (4 MB, sha256
`2e79b0f4...d91313`, not in git).

**After that**, update without opening anything:

```sh
# over WiFi (or the dashboard's "Update C3 firmware" button)
curl --data-binary @esp32c3/.pio/build/c3/firmware.bin http://<puck-ip>/ota
# or through the STM32's USB port
tools/puck.py --usb /dev/ttyACM1 c3-ota esp32c3/.pio/build/c3/firmware.bin
```

New images are marked good once they have run 10 s **and** heard from the
STM32 **and** have WiFi up (own AP, or an IP from the router); a crash before
that, or no link or WiFi within 60 s, rolls back to the previous one. An
upload that stalls (3 receive timeouts of 5 s in a row) is abandoned. Tested on the board: an image built with
`PLATFORMIO_BUILD_FLAGS=-DPUCK_CRASH_TEST` aborts 3 s after boot, and the
bootloader went straight back to the previous slot. OTA over WiFi moves the
830 KB image in about 7 s.

The STM32 can also act as a raw USB-serial bridge to the C3
(`tools/puck.py --usb /dev/ttyACM1 bridge`, or open the port at 1500 baud).
The C3 UART then follows the host baud rate, and RTS/DTR drive the C3 enable
line like a standard auto-reset circuit. Set 1200 baud to leave bridge mode.

### WiFi

The C3 joins the network saved in its NVS. If there is none, or it can't
join within 15 s, it starts its own access point `puck-xxxx` (password
`puckpuck`, address 192.168.4.1).

Set it up from the dashboard's WiFi panel (scan, pick a network, enter the
password, save; the puck reboots to apply it), or from the command line:

```sh
tools/puck.py --usb /dev/ttyACM1 c3-wifi sta "<ssid>" "<password>"
tools/puck.py --usb /dev/ttyACM1 c3-wifi ap         # back to its own access point
```

## Using it

```sh
tools/puck.py --usb /dev/ttyACM1 monitor     # over USB
tools/puck.py --udp 192.168.4.1 monitor      # over WiFi
tools/puck.py --usb /dev/ttyACM1 rate 400    # IMU output rate
```

`monitor` prints every message, with NAV-PVT and NAV-SAT decoded.

### Recording a drive

```sh
tools/record.py record --udp <puck-ip> -o drive    # Ctrl-C to stop
tools/record.py export drive.puck                  # re-export later
```

`drive.puck` holds every frame exactly as received (IMU at full rate, all
UBX, barometer, compass, status, time sync) with the laptop's receive time,
so it can be exported again by a newer exporter. When recording stops it
writes:

- `drive.gpx`: one track point per NAV-PVT with a fix (10 Hz), with speed and
  course (Garmin TrackPointExtension, read by most tools) plus `puck:`
  extensions: accuracy, vertical speed, pressure, temperature, pressure
  altitude, pitch, roll, yaw rate and the compass field
- `drive_pvt.csv`, `_imu.csv`, `_baro.csv`, `_mag.csv`, `_sat.csv`,
  `_status.csv`, `_timesync.csv`: every message in full; all carry the
  device time `t_us`, and `_pvt.csv` maps it to GNSS UTC

### Soak test

For long runs, `tools/soak.py <puck-ip> [--hours 12] [--csv soak.csv]` logs
one CSV row a minute (STM32 and C3 health, free heap, RSSI, UDP loss, GNSS)
and prints an `EVENT` line the moment something happens: a restart of either
chip with its reset cause, a fault, rising error counters, a sensor flag
change, or the puck going offline (on battery, that time is the runtime).

### Dashboard

The C3 serves a dashboard at `http://<puck-ip>/`:

- **Telemetry tiles:** speed, heading (compass: gyro + GNSS, or GNSS course), attitude, GNSS satellites and
  fix, position accuracy, yaw rate, altitude (GNSS, or barometric without a
  fix), battery, link rate.
- **Satellites:** sky plot (north up, horizon at the edge; filled = used in
  the fix, colour = constellation), signal strength (C/N0) bars and
  used/seen counts per constellation, from NAV-SAT.
- **Panels:** IMU and pressure plots, GNSS details with a map link, clock
  sync and GPS time, STM32 and C3 health counters with IMU rate control, and
  WiFi setup.

It lives in `web/` (qrp, bundled with esbuild into one gzipped HTML file that
is embedded in the C3 firmware). Without the C3, a laptop-side bridge serves
it with the STM32's USB stream:

```sh
cd web
yarn
yarn build          # dist/index.html and esp32c3/www/index.html.gz
yarn web            # http://localhost:8420 from /dev/ttyACM1 (env: SERIAL_PORT, PORT)
yarn test && yarn lint
```

Rebuild the C3 firmware after `yarn build` to embed the new page. The bridge
holds the serial port, so send commands through it (the dashboard, or its
WebSocket) rather than with `tools/puck.py` while it runs.

### Dragon Labs CR-8

The CR-8 takes external 10 MHz and 1PPS references (3.3 V CMOS). Its DF
application (`dlcr_rdf`, Mapping tab) reads position from a **gpsd server**,
and the puck is one: enter the puck's address and port 2947 under
"GPSD Server". Anything else that speaks gpsd works the same way:

```sh
gpspipe -w <puck-ip>:2947      # or: cgps <puck-ip>:2947
```

The C3 serves gpsd's JSON protocol on TCP 2947 (up to 4 clients): `VERSION`
on connect, `?WATCH`, `?POLL`, `?DEVICES`, `?VERSION`; `TPV` from every
NAV-PVT (10 Hz: position, altitudes, speed, `track` = course over ground,
velocities, accuracies), `SKY` from NAV-SAT (1 Hz, gpsd PRN numbering).
Without a fix, TPV carries `mode` 1 and no position, as gpsd does.

**Heading.** The STM32 computes the vehicle heading itself (`stm32/src/heading.c`)
and sends it as ATT, which the C3 serves as gpsd `ATT` (`heading`, plus
`puck_heading_acc`, `puck_source`, `puck_stationary`):

- the gyro's rate about the vertical (taken from the accelerometer, so the
  roof's slope and the puck's rotation on it don't matter) carries the
  heading through turns and stops
- GNSS course corrects it while moving above 2 m/s, faster the better its
  `headAcc`; the first course starts it (until then `heading` is absent)
- standing still (GNSS speed ~0 and a quiet IMU for 1 s) freezes the heading
  and learns the gyro bias (20 s time constant)
- "up" follows the accelerometer only while nothing but gravity acts on it,
  so centripetal acceleration in turns doesn't bend it

Checked on the host with simulated drives: a 90° turn on gyro alone lands
within 0.3°, 10 minutes parked with a 0.5°/s gyro bias holds the heading,
a 10° tilt changes nothing. Not yet checked on a real drive.

dlcr_rdf 0.6.0's gpsd client crashes on such a no-fix TPV (it reads `lat`
unconditionally); a fix, plus reading `track` as heading while moving, is in
a local git repo of the host tools, to send upstream, together with bearing
lines on the Mapping tab (heading from ATT, else `track`, + mount offset +
array azimuth; live line green, history translucent orange, fading).

## Troubleshooting

- **STATUS `fault_pc`** is the program counter of the last HardFault; resolve
  it with `arm-none-eabi-addr2line -e stm32/.pio/build/speedybee_f405_mini/firmware.elf <pc>`.
- **STATUS `wdg_cp`** is the main loop step that was running when the
  watchdog last reset the board (1 USB, 2 USB input, 3 C3 input, 4 GNSS,
  5 IMU, 6 baro, 7 status).
- **`reset`** is `RCC_CSR >> 24`: 0x04 pin, 0x08 power-on, 0x10 software,
  0x20 watchdog.
- **Fast-blinking blue LED** means no GNSS data: check the receiver wiring
  and power; STATUS `gps_baud` shows the baud rate being probed.
- **Weak GNSS (C/N0 under 30 dBHz):** first rule out our own electronics:
  UBX-MON-RF (poll class 0x0A id 0x38 through `CMD_GPS_UBX`) reports the
  receiver's jamming indicator `jamInd` (0-255). In the assembled puck it
  reads 2-6 (clean), so weak signals indoors are just the building.
- **WebSocket CRC errors on the dashboard** came from sends that timed out
  part way on a weak link (fixed in C3 fw 5: such a client is closed and
  reconnects). `ws_drops` in `/status` counts them.
- **Puck gone from the network, STM32 still powered:** on 2026-12-25 the
  C3 went silent after a few minutes of weak signal (RSSI -85) and stayed
  silent for an hour until a power cycle. Since C3 fw 10 it heals itself:
  client mode restarts after `STA_LOST_RESTART_S` (120 s) without an IP,
  and a hung task panics and reboots (task watchdog). `/status` reports
  `wifi_disconnects`, `wifi_last_reason` (`wifi_err_reason_t`, e.g. 200
  beacon timeout, 201 AP not found) and `reset_reason` (`esp_reset_reason_t`:
  1 power-on, 3 software, 4 panic, 6 task watchdog, 9 brownout); `soak.py`
  logs each drop and restart.

## Layout

```
proto/     wire protocol shared by all sides
stm32/     STM32F405 firmware (libopencm3)
esp32c3/   ESP32-C3 firmware (ESP-IDF); www/ holds the built dashboard
web/       dashboard and laptop-side USB to WebSocket bridge (Node)
case/      3D-printed case (build123d)
tools/     host tools (puck.py, record.py, soak.py)
docs/      build photos
logs/      soak test output, not in git
manuals/   board manual, not in git
ref/       local reference material (Betaflight, ArduPilot, qrp, backups), not in git
```

The Betaflight flash backup in `ref/betaflight_flash_backup.bin` restores the
original firmware with
`dfu-util -a 0 -s 0x08000000 -D ref/betaflight_flash_backup.bin`.
