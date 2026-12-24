# Puck

A battery-powered, magnet-mounted roof puck that streams **GNSS, IMU and
barometer** data from a car to a laptop over WiFi with accurate timestamps.
It provides vehicle position and heading for mobile radio direction finding
with a Dragon Labs CR-8 coherent receiver, where every degree of heading
error is a degree of bearing error.

It is built from off-the-shelf drone parts:

| Part | Role |
| --- | --- |
| SpeedyBee F405 Mini flight controller | STM32F405 + ICM-42688P IMU + DPS310 barometer + onboard ESP32-C3 |
| u-blox M10 GNSS module | Position and velocity, 10 Hz |
| Battery + 5 V supply | See [Power](#power) |

Both microcontrollers run custom firmware from this repo; Betaflight and
ArduPilot are not used.

```
 M10 GNSS ──UART6──┐
 ICM-42688P ─SPI1──┤ STM32F405 ──UART4 1 Mbaud──> ESP32-C3 ──WiFi──> laptop
 DPS310 ─────I2C1──┘     │                        (UDP 4210, WebSocket /ws)
                         └──USB CDC──> laptop (same stream, plus C3 bridge)
```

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
[`proto/puck_proto.h`](proto/puck_proto.h):

```
A5 5A | len u16 | type u8 | seq u8 | payload | crc16 (CCITT-FALSE over len..payload)
```

Little endian. Over UDP, each datagram is one frame. Over WebSocket, each
message holds one or more frames (batched every 20 ms).

| Type | Message | Rate | Content |
| --- | --- | --- | --- |
| 0x01 | IMU | 200 Hz (configurable) | Mean of 1 kHz samples: gyro rad/s, accel m/s², temperature, timestamp of last sample, window length |
| 0x02 | UBX | 10 Hz NAV-PVT, plus anything else enabled | Raw u-blox message with the arrival time of its first byte |
| 0x03 | PPS | 1 Hz | Timestamp of the PPS edge (optional, needs the PPS wire, see below) |
| 0x04 | STATUS | 1 Hz | Health flags, counters, battery, reset cause, last fault |
| 0x05 | TIMESYNC | on request | Host timestamp echoed with device time, for clock offset estimation |
| 0x08 | BARO | 16 Hz | Pressure Pa, temperature °C |
| 0x40 | C3_STATUS | 1 Hz | WiFi mode, IP, RSSI, link counters |

Commands go the other way (types 0x80+ for the STM32, 0xC0+ for the C3).

IMU values are in the **sensor frame** of the ICM-42688P, not rotated to the
board or the car. The mounting rotation is estimated on the laptop.

### Timing on the laptop

1. Send TIMESYNC a few times per second and keep the samples with the
   lowest round-trip time; they give the offset between laptop clock and
   device clock.
2. Convert every timestamp to laptop time with that offset.
3. Interpolate the pose to the middle of each DF integration window.

The UBX arrival timestamp trails the actual GNSS epoch by the receiver's
output latency (tens of ms, roughly constant). With the PPS wire connected,
PPS plus `iTOW` gives the exact epoch time instead.

## Hardware notes

Pins come from the Betaflight target and ArduPilot hwdef for this board.

| Function | STM32 pins | Board pads |
| --- | --- | --- |
| GNSS UART | USART6 PC6 TX / PC7 RX | T6 / R6 |
| GNSS PPS (optional) | PA3 | R2 |
| C3 link | UART4 PA0 TX / PA1 RX | internal |
| C3 enable | PB11 (high = on) | internal |
| IMU | SPI1, CS PA4, INT PC4 | internal |
| Barometer | I2C1 PB8/PB9, 0x76 | internal |
| Battery sense | PC0, 1:11 divider | VBAT |
| Status LED | PC13 | blue LED |

The GPS goes on the `4V5 G T6 R6` pads (bottom-left edge, with `DA CL`
for the compass, which stays unconnected). 4V5 is powered from USB as well, so
the GNSS works on the bench.

LEDs (from the SpeedyBee manual in `manuals/`): red is power, green is the C3's
Bluetooth status in stock firmware, blue is driven by this firmware.

Status LED: short blink once per second when GNSS data is flowing, fast
blink when not, solid in C3 bridge mode.

### Power

The board's onboard regulators need a 3S-6S input. For a 1S cell, feed a
regulated 5 V (boost converter) into a 5 V pad, or use a USB power bank. Do
not connect the cell to VBAT as well when feeding 5 V.

### Mounting

Put it at the centre of the roof with a clear sky view. Mount it rigidly,
since any rocking goes straight into the IMU. Keep it well away from the DF
array, or in its exact centre. Use ASA, not PLA, for the enclosure, and add
a tether.

## Building and flashing

### STM32 (PlatformIO + libopencm3)

```sh
cd stm32
pio run                                     # build
tools/puck.py --usb /dev/ttyACM1 dfu        # reboot running firmware into DFU
pio run -t upload                           # flash over DFU
```

The first time (or if the firmware is wedged), hold BOOT while plugging in
USB to get into DFU.

### ESP32-C3 (PlatformIO + ESP-IDF)

ESP-IDF in PlatformIO needs Python 3.10-3.13:

```sh
cd esp32c3
uv tool run --python 3.12 --from platformio pio run
```

**First flash** has to go through the C3's own UART0 pads, because the STM32
link is wired to the C3's application UART, not its ROM bootloader. Use a 3.3 V
USB-serial adapter on C3 TX (GPIO21), RX (GPIO20) and GND, and hold GPIO9 low
while the board powers up. Back up the stock firmware before writing:

```sh
esptool --chip esp32c3 -p /dev/ttyUSB0 read-flash 0 ALL c3_stock.bin
uv tool run --python 3.12 --from platformio pio run -t upload --upload-port /dev/ttyUSB0
```

**After that**, update without opening anything:

```sh
# through the STM32 USB port
tools/puck.py --usb /dev/ttyACM1 c3-ota esp32c3/.pio/build/c3/firmware.bin
# or over WiFi
curl --data-binary @esp32c3/.pio/build/c3/firmware.bin http://<puck-ip>/ota
```

New images are marked good after 10 s of running; a crash before that rolls
back to the previous one.

The STM32 can also act as a raw USB-serial bridge to the C3
(`tools/puck.py --usb ... bridge`, or open the port at 1500 baud). RTS/DTR
then drive the C3 enable line like a standard auto-reset circuit. Set 1200 baud
to leave bridge mode.

### WiFi

By default the C3 starts its own access point `puck-xxxx`, password
`puckpuck`, at 192.168.4.1. To join an existing network instead:

```sh
tools/puck.py --usb /dev/ttyACM1 c3-wifi sta "<ssid>" "<password>"
```

If that network can't be joined within 15 s, it falls back to its own access
point.

## Using it

```sh
tools/puck.py --usb /dev/ttyACM1 monitor     # over USB
tools/puck.py --udp 192.168.4.1 monitor      # over WiFi
tools/puck.py --usb /dev/ttyACM1 rate 400    # IMU output rate
```

A browser dashboard is served by the C3 at `http://<puck-ip>/`: live
telemetry tiles (speed, course, attitude, GNSS, altitude, battery, link),
IMU and pressure plots, clock sync and GPS time, system counters, and WiFi
setup (scan, join a network, or go back to the puck's own access point).

### Dashboard development

The dashboard lives in `web/` (qrp, bundled with esbuild into one HTML file).
Without the C3, a laptop-side bridge serves it with the STM32's USB stream:

```sh
cd web
yarn
yarn build          # dist/index.html and esp32c3/www/index.html.gz
yarn web            # http://localhost:8420, reads /dev/ttyACM1 (SERIAL_PORT, PORT)
```

Rebuild the C3 firmware after `yarn build` to embed the new page.

## Layout

```
proto/     wire protocol shared by all three sides
stm32/     STM32F405 firmware (libopencm3)
esp32c3/   ESP32-C3 firmware (ESP-IDF)
web/      dashboard and laptop-side USB to WebSocket bridge (Node)
tools/    host tools
ref/       local reference material (Betaflight, ArduPilot, backups), not in git
```

The Betaflight flash backup in `ref/betaflight_flash_backup.bin` restores the
original firmware with
`dfu-util -a 0 -s 0x08000000 -D ref/betaflight_flash_backup.bin`.
