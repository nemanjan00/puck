#!/usr/bin/env python3
"""Puck host tool: decode the stream, send commands.

  puck.py --usb /dev/ttyACM1 monitor        print decoded frames
  puck.py --udp 192.168.4.1 monitor         same, over WiFi
  puck.py --usb /dev/ttyACM1 dfu            reboot the STM32 into DFU
  puck.py --usb /dev/ttyACM1 bridge         turn USB into a raw C3 UART bridge
  puck.py --usb /dev/ttyACM1 esp-reset      pulse the C3 enable line
  puck.py --usb /dev/ttyACM1 rate 400       IMU output rate
  puck.py --usb /dev/ttyACM1 c3-ota fw.bin  update the C3 through the STM32
  puck.py --udp 10.0.0.5 stm32-ota fw.bin   update the STM32 application over the network
"""
import argparse
import socket
import struct
import sys
import time
import zlib

SYNC = b"\xa5\x5a"
UDP_PORT = 4210

MSG_IMU, MSG_UBX, MSG_PPS, MSG_STATUS, MSG_TIMESYNC, MSG_LOG, MSG_ACK, MSG_BARO, MSG_MAG, MSG_ATT = range(1, 11)
ATT_SOURCES = ("none", "gnss", "gyro")
MSG_C3_STATUS, MSG_C3_ACK, MSG_C3_LOG = 0x40, 0x41, 0x42
CMD_TIMESYNC, CMD_IMU_RATE, CMD_GPS_UBX, CMD_REBOOT, CMD_ESP_BRIDGE, CMD_ESP_EN = range(0x80, 0x86)
CMD_STM_BEGIN, CMD_STM_DATA, CMD_STM_END = range(0x86, 0x89)
ACK_OK, ACK_ERROR, ACK_REBOOTING, ACK_BAD_CRC, ACK_BAD_SIZE = range(5)
CMD_C3_PING, CMD_C3_OTA_BEGIN, CMD_C3_OTA_DATA, CMD_C3_OTA_END, CMD_C3_REBOOT, CMD_C3_WIFI = range(0xC0, 0xC6)


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(type_, payload=b"", seq=0):
    body = struct.pack("<HBB", len(payload), type_, seq) + payload
    return SYNC + body + struct.pack("<H", crc16(body))


class Parser:
    def __init__(self):
        self.buf = bytearray()
        self.errors = 0

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                del self.buf[:-1]
                return out
            del self.buf[:i]
            if len(self.buf) < 6:
                return out
            n = struct.unpack_from("<H", self.buf, 2)[0]
            if n > 1024:
                del self.buf[:2]
                self.errors += 1
                continue
            if len(self.buf) < 8 + n:
                return out
            frame = bytes(self.buf[: 8 + n])
            if crc16(frame[2:-2]) == struct.unpack_from("<H", frame, 6 + n)[0]:
                out.append((frame[4], frame[5], frame[6:-2]))
                del self.buf[: 8 + n]
            else:
                self.errors += 1
                del self.buf[:2]


class Link:
    def __init__(self, args):
        self.parser = Parser()
        if args.usb:
            import serial

            self.ser = serial.Serial(args.usb, 115200, timeout=0.05)
            self.ser.dtr = True
            self.sock = None
        else:
            self.ser = None
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.settimeout(0.05)
            self.addr = (args.udp, UDP_PORT)

    def send(self, type_, payload=b""):
        f = encode(type_, payload)
        if self.ser:
            self.ser.write(f)
        else:
            self.sock.sendto(f, self.addr)

    def recv(self):
        try:
            data = self.ser.read(4096) if self.ser else self.sock.recv(2048)
        except socket.timeout:
            return []
        return self.parser.feed(data)

    def wait(self, types, timeout=1.0):
        end = time.time() + timeout
        while time.time() < end:
            for t, s, p in self.recv():
                if t in types:
                    return t, p
        return None, None


def nav_pvt(p):
    (itow, year, month, day, hour, minute, sec, valid, tacc, nano, fix, flags, flags2, numsv, lon, lat, height,
     hmsl, hacc, vacc, veln, vele, veld, gspeed, headmot, sacc, headacc, pdop) = struct.unpack_from(
        "<IHBBBBBBIiBBBBiiiiIIiiiiiIIH", p)
    return (f"PVT itow={itow} {year}-{month:02}-{day:02} {hour:02}:{minute:02}:{sec:02} fix={fix} sv={numsv} "
            f"lat={lat * 1e-7:.7f} lon={lon * 1e-7:.7f} h={hmsl / 1e3:.1f}m hacc={hacc / 1e3:.2f}m "
            f"v={gspeed / 1e3:.2f}m/s hdg={headmot * 1e-5:.1f}")


def describe(t, p):
    if t == MSG_IMU:
        ts, dt, n, gx, gy, gz, ax, ay, az, temp = struct.unpack("<QIB6fh", p)
        return f"IMU t={ts} dt={dt} n={n} g=[{gx:+.4f} {gy:+.4f} {gz:+.4f}] a=[{ax:+.3f} {ay:+.3f} {az:+.3f}] {temp / 100:.1f}C"
    if t == MSG_UBX:
        ts, cls, id_ = struct.unpack_from("<QBB", p)
        body = p[10:]
        if (cls, id_) == (0x01, 0x07) and len(body) >= 92:
            return f"UBX t={ts} " + nav_pvt(body)
        if (cls, id_) == (0x01, 0x35) and len(body) >= 8:
            n = body[5]
            sats = [body[8 + 12 * i: 20 + 12 * i] for i in range(n) if 20 + 12 * i <= len(body)]
            used = sum(1 for b in sats if struct.unpack_from("<I", b, 8)[0] & 0x08)
            best = sorted((b[2] for b in sats), reverse=True)[:4]
            return f"UBX t={ts} NAV-SAT {len(sats)} tracked, {used} used, best C/N0 {best} dBHz"
        if cls == 0x0A and id_ == 0x04:
            return f"UBX t={ts} MON-VER " + body[:30].split(b"\0")[0].decode(errors="replace")
        return f"UBX t={ts} {cls:02x}-{id_:02x} len={len(body)}"
    if t == MSG_BARO:
        ts, pa, tc = struct.unpack("<Qff", p)
        return f"BARO t={ts} p={pa:.1f}Pa T={tc:.2f}C"
    if t == MSG_MAG:
        ts, x, y, z, ovl = struct.unpack("<QfffB", p)
        return f"MAG t={ts} [{x:+.1f} {y:+.1f} {z:+.1f}] uT |B|={(x*x+y*y+z*z) ** 0.5:.1f}" + (" OVERFLOW" if ovl else "")
    if t == MSG_PPS:
        ts, count = struct.unpack("<QI", p)
        return f"PPS t={ts} #{count}"
    if t == MSG_STATUS:
        f = struct.unpack("<Q9IHHBBIB", p)
        names = ["t", "flags", "gps_baud", "imu_samples", "imu_gaps", "ubx_frames", "ubx_errors", "link_rx",
                 "link_err", "tx_drops", "vbat_mv", "imu_hz", "reset", "fw", "fault_pc", "wdg_cp"]
        d = dict(zip(names, f))
        d["flags"] = f"{d['flags']:#x}"
        d["reset"] = f"{d['reset']:#x}"
        d["fault_pc"] = f"{d['fault_pc']:#x}"
        return "STATUS " + " ".join(f"{k}={v}" for k, v in d.items())
    if t == MSG_ATT:
        ts, hdg, acc, pitch, roll, rate, bias, src, still = struct.unpack("<Q6fBB", p)
        return (f"ATT t={ts} heading={hdg:.2f}±{acc:.2f} src={ATT_SOURCES[src] if src < 3 else src} "
                f"still={still} pitch={pitch:+.1f} roll={roll:+.1f} rate={rate:+.2f}dps bias={bias:+.4f}dps")
    if t == MSG_TIMESYNC:
        h, d = struct.unpack("<QQ", p)
        return f"TIMESYNC host={h} dev={d}"
    if t == MSG_ACK:
        return f"ACK cmd={p[0]:#x} result={p[1]}"
    if t == MSG_C3_STATUS:
        up, rxf, rxe, utx, ud, urx, rssi, mode, cl, fw, ip = struct.unpack("<Q5IbBBBI", p)
        return (f"C3 up={up / 1e6:.0f}s uart_rx={rxf} err={rxe} udp_tx={utx} drops={ud} udp_rx={urx} "
                f"rssi={rssi} mode={mode} clients={cl} fw={fw} ip={socket.inet_ntoa(struct.pack('<I', ip))}")
    if t in (MSG_LOG, MSG_C3_LOG):
        return "LOG " + p.decode(errors="replace")
    if t == MSG_C3_ACK:
        return f"C3 ACK cmd={p[0]:#x} result={p[1]}"
    return f"type={t:#x} len={len(p)}"


def monitor(link, args):
    counts = {}
    last = time.time()
    while True:
        link.send(CMD_TIMESYNC, struct.pack("<Q", time.monotonic_ns()))
        end = time.time() + 0.5
        while time.time() < end:
            for t, s, p in link.recv():
                counts[t] = counts.get(t, 0) + 1
                if t == MSG_IMU and not args.all:
                    continue
                print(describe(t, p), flush=True)
        if time.time() - last >= 5:
            print("rates/s:", {hex(k): round(v / (time.time() - last), 1) for k, v in counts.items()},
                  "crc_err:", link.parser.errors, flush=True)
            counts.clear()
            last = time.time()


def c3_ota(link, path):
    img = open(path, "rb").read()
    link.send(CMD_C3_OTA_BEGIN, struct.pack("<I", len(img)))
    t, p = link.wait({MSG_C3_ACK}, 10)
    if t is None or p[1] != 0:
        sys.exit(f"OTA begin failed: {p!r}")
    chunk = 512
    for off in range(0, len(img), chunk):
        for attempt in range(5):
            link.send(CMD_C3_OTA_DATA, struct.pack("<I", off) + img[off:off + chunk])
            t, p = link.wait({MSG_C3_ACK}, 2)
            if t and p[0] == CMD_C3_OTA_DATA and p[1] == 0:
                break
        else:
            sys.exit(f"OTA failed at {off}")
        print(f"\r{off + chunk}/{len(img)}", end="", flush=True)
    print()
    link.send(CMD_C3_OTA_END)
    t, p = link.wait({MSG_C3_ACK}, 10)
    print("OTA end:", "ok" if t and p[1] == 0 else f"failed {p!r}")


def wait_ack(link, cmd, timeout):
    """ACK for cmd (other traffic is skipped); None on timeout."""
    end = time.time() + timeout
    while time.time() < end:
        for t, s, p in link.recv():
            if t == MSG_ACK and p[0] == cmd:
                return p[1]
    return None


def stm32_ota(link, path):
    img = open(path, "rb").read()
    crc = zlib.crc32(img)
    print(f"{path}: {len(img)} bytes, crc32 {crc:08x}")

    # The application answers BEGIN by rebooting into the bootloader, which
    # answers it by erasing staging (~1-2 s); keep asking until it does.
    begin = struct.pack("<II", len(img), crc)
    end = time.time() + 30
    while True:
        if time.time() > end:
            sys.exit("no answer from the bootloader")
        link.send(CMD_STM_BEGIN, begin)
        r = wait_ack(link, CMD_STM_BEGIN, 4)
        if r == ACK_OK:
            break
        if r == ACK_REBOOTING:
            print("application rebooting into the bootloader")
            time.sleep(0.5)
        elif r is not None:
            sys.exit(f"BEGIN refused: {r}")

    chunk = 512
    t0 = time.time()
    for off in range(0, len(img), chunk):
        for attempt in range(8):
            link.send(CMD_STM_DATA, struct.pack("<I", off) + img[off:off + chunk])
            r = wait_ack(link, CMD_STM_DATA, 1.5)
            if r == ACK_OK:
                break
            if r is not None and r != ACK_OK:
                sys.exit(f"DATA at {off} refused: {r}")
        else:
            sys.exit(f"no ACK for DATA at {off}")
        print(f"\r{min(off + chunk, len(img))}/{len(img)}", end="", flush=True)
    print(f"  ({time.time() - t0:.1f} s)")

    link.send(CMD_STM_END)
    r = wait_ack(link, CMD_STM_END, 5)
    if r != ACK_OK:
        sys.exit(f"END failed: {r}")
    print("verified, bootloader applies it and starts the new application")

    end = time.time() + 20
    next_ping = 0
    while time.time() < end:
        if time.time() >= next_ping:
            link.send(CMD_TIMESYNC, struct.pack("<Q", time.monotonic_ns()))
            next_ping = time.time() + 0.5
        for t, s, p in link.recv():
            if t == MSG_STATUS:
                print("application back:", describe(t, p))
                return
    sys.exit("application did not come back within 20 s")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--usb", help="STM32 USB CDC port")
    g.add_argument("--udp", help="C3 address")
    ap.add_argument("cmd", choices=["monitor", "dfu", "reboot", "bridge", "esp-reset", "esp-off", "esp-on", "rate",
                                    "c3-ota", "c3-reboot", "c3-wifi", "stm32-ota"])
    ap.add_argument("arg", nargs="*")
    ap.add_argument("--all", action="store_true", help="monitor: print every IMU frame too")
    args = ap.parse_args()
    link = Link(args)

    if args.cmd == "monitor":
        monitor(link, args)
    elif args.cmd in ("dfu", "reboot"):
        link.send(CMD_REBOOT, bytes([1 if args.cmd == "dfu" else 0]))
    elif args.cmd == "bridge":
        baud = int(args.arg[0]) if args.arg else 115200
        link.send(CMD_ESP_BRIDGE, struct.pack("<I", baud))
        t, p = link.wait({MSG_ACK})
        print(describe(t, p) if t else "no ack")
    elif args.cmd in ("esp-reset", "esp-off", "esp-on"):
        link.send(CMD_ESP_EN, bytes([{"esp-reset": 2, "esp-off": 0, "esp-on": 1}[args.cmd]]))
    elif args.cmd == "rate":
        link.send(CMD_IMU_RATE, struct.pack("<H", int(args.arg[0])))
    elif args.cmd == "c3-ota":
        c3_ota(link, args.arg[0])
    elif args.cmd == "stm32-ota":
        stm32_ota(link, args.arg[0])
    elif args.cmd == "c3-reboot":
        link.send(CMD_C3_REBOOT)
    elif args.cmd == "c3-wifi":
        mode = {"ap": 1, "sta": 2}[args.arg[0]]
        ssid = args.arg[1].encode() if len(args.arg) > 1 else b""
        pw = args.arg[2].encode() if len(args.arg) > 2 else b""
        link.send(CMD_C3_WIFI, bytes([mode]) + ssid + b"\0" + pw + b"\0")
    if args.cmd not in ("monitor", "c3-ota", "bridge", "stm32-ota"):
        t, p = link.wait({MSG_ACK, MSG_C3_ACK}, 1)
        print(describe(t, p) if t else "no ack")


if __name__ == "__main__":
    main()
