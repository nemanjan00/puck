#!/usr/bin/env python3
"""Record everything the puck sends, then export GPX and CSV.

  record.py record --udp 10.69.2.78 [-o drive]   # Ctrl-C to stop
  record.py record --usb /dev/ttyACM1 [-o drive]
  record.py export drive.puck                    # (re)write the exports

`record` writes <name>.puck: every frame exactly as received (IMU at full
rate, all UBX, baro, compass, status, time sync), each with the laptop's
receive time. Nothing is decoded or dropped while recording, so the raw file
can always be exported again with a newer exporter.

`export` (run automatically when recording stops) writes next to it:

  <name>.gpx           track, one point per NAV-PVT with a fix, with speed,
                       course, accuracy, satellites, barometer, attitude,
                       yaw rate and compass in each point's extensions
  <name>_pvt.csv       every NAV-PVT (10 Hz), fix or not
  <name>_imu.csv       every IMU frame, board axes (forward, left, up)
  <name>_baro.csv      pressure, temperature, pressure altitude
  <name>_mag.csv       compass, chip axes, µT
  <name>_sat.csv       NAV-SAT, one row per satellite per second
  <name>_att.csv       heading (gyro + GNSS), source, pitch, roll, 20 Hz
  <name>_status.csv    STM32 health once a second
  <name>_timesync.csv  laptop send/receive time against device time

Every CSV row carries the device timestamp t_us (STM32, microseconds since
boot), so the files join on it; *_pvt.csv maps t_us to GNSS UTC.

.puck format: the line "PUCKLOG1\\n", then records of
<u64 laptop receive time, ns since the Unix epoch> <u16 n> <n bytes: one frame>,
little endian.
"""
import argparse
import csv
import math
import os
import struct
import sys
import time
from datetime import datetime, timedelta, timezone
from xml.sax.saxutils import escape

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import puck  # noqa: E402

MAGIC = b"PUCKLOG1\n"
REC = struct.Struct("<QH")
PING_S = 0.5
G = 9.80665
P0_HPA = 1013.25
GNSS_NAMES = {0: "GPS", 1: "SBAS", 2: "Galileo", 3: "BeiDou", 5: "QZSS", 6: "GLONASS"}
PVT_FMT = "<IHBBBBBBIiBBBBiiiiIIiiiiiIIH"


# --- recording -------------------------------------------------------------

def record(args):
    link = puck.Link(args)
    name = args.output or time.strftime("puck-%Y%m%d-%H%M%S")
    path = name if name.endswith(".puck") else name + ".puck"
    counts = {}
    start = time.time()
    next_ping = next_line = 0
    with open(path, "wb") as out:
        out.write(MAGIC)
        try:
            while True:
                now = time.time()
                if now >= next_ping:
                    # keeps the C3 sending UDP to us, and maps device time to laptop time
                    link.send(puck.CMD_TIMESYNC, struct.pack("<Q", time.time_ns()))
                    next_ping = now + PING_S
                for t, s, p in link.recv():
                    frame = puck.encode(t, p, s)
                    out.write(REC.pack(time.time_ns(), len(frame)) + frame)
                    counts[t] = counts.get(t, 0) + 1
                if now >= next_line:
                    next_line = now + 1
                    print(f"\r{path}: {now - start:6.0f} s, {sum(counts.values())} frames, "
                          f"{counts.get(puck.MSG_IMU, 0)} IMU, {counts.get(puck.MSG_UBX, 0)} UBX, "
                          f"{os.path.getsize(path) / 1e6:.1f} MB", end="", flush=True)
        except KeyboardInterrupt:
            pass
    print(f"\nstopped after {time.time() - start:.0f} s")
    export(path)


# --- reading ---------------------------------------------------------------

def frames(path):
    """(laptop ns, type, seq, payload) for every frame in a .puck file."""
    with open(path, "rb") as f:
        if f.read(len(MAGIC)) != MAGIC:
            raise SystemExit(f"{path}: not a puck recording")
        parser = puck.Parser()
        while True:
            hdr = f.read(REC.size)
            if len(hdr) < REC.size:
                return
            host_ns, n = REC.unpack(hdr)
            data = f.read(n)
            if len(data) < n:
                return  # cut short (recorder killed mid-write)
            for t, s, p in parser.feed(data):
                yield host_ns, t, s, p


def board(v):
    """ICM-42688P sensor axes to board axes (forward, left, up)."""
    return (-v[1], v[0], v[2])


def pvt_fields(body):
    keys = ["itow", "year", "month", "day", "hour", "minute", "sec", "valid", "tacc", "nano", "fix", "flags",
            "flags2", "numsv", "lon", "lat", "height", "hmsl", "hacc", "vacc", "veln", "vele", "veld", "gspeed",
            "headmot", "sacc", "headacc", "pdop"]
    return dict(zip(keys, struct.unpack_from(PVT_FMT, body)))


def pvt_utc(v):
    if not (v["valid"] & 0x03) == 0x03:  # date and time valid
        return None
    try:
        base = datetime(v["year"], v["month"], v["day"], v["hour"], v["minute"], v["sec"], tzinfo=timezone.utc)
    except ValueError:
        return None
    return base + timedelta(microseconds=v["nano"] / 1000)


# --- export ----------------------------------------------------------------

class Writers:
    def __init__(self, base):
        self.base = base
        self.files = {}

    def row(self, kind, header, values):
        if kind not in self.files:
            f = open(f"{self.base}_{kind}.csv", "w", newline="")
            w = csv.writer(f)
            w.writerow(header)
            self.files[kind] = (f, w)
        self.files[kind][1].writerow(values)

    def close(self):
        for f, _ in self.files.values():
            f.close()
        return sorted(f"{self.base}_{k}.csv" for k in self.files)


class Window:
    """Means of IMU and compass data between two GPX points."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.n = 0
        self.accel = [0.0, 0.0, 0.0]
        heading = getattr(self, "heading", None)
        self.yaw_rate = 0.0
        self.mag = None
        self.heading = heading  # the latest ATT stays valid across points

    def add_imu(self, accel, gyro):
        self.n += 1
        self.accel = [a + b for a, b in zip(self.accel, accel)]
        self.yaw_rate += gyro[2]

    def attitude(self):
        if not self.n:
            return None
        a = [x / self.n for x in self.accel]
        pitch = math.degrees(math.atan2(a[0], math.hypot(a[1], a[2])))
        roll = math.degrees(math.atan2(a[1], a[2]))
        return pitch, roll, math.degrees(self.yaw_rate / self.n)


def export(path):
    base = path[:-5] if path.endswith(".puck") else path
    w = Writers(base)
    win = Window()
    baro = None
    points = []
    t0 = None

    for host_ns, t, s, p in frames(path):
        if t == puck.MSG_IMU:
            t_us, dt_us, n = struct.unpack_from("<QIB", p)
            gyro = board(struct.unpack_from("<3f", p, 13))
            accel = board(struct.unpack_from("<3f", p, 25))
            temp = struct.unpack_from("<h", p, 37)[0] / 100
            win.add_imu(accel, gyro)
            w.row("imu", ["t_us", "dt_us", "n", "gyro_fwd_rad_s", "gyro_left_rad_s", "gyro_up_rad_s",
                          "accel_fwd_m_s2", "accel_left_m_s2", "accel_up_m_s2", "temp_c"],
                  [t_us, dt_us, n, *(f"{x:.6f}" for x in gyro), *(f"{x:.5f}" for x in accel), temp])
        elif t == puck.MSG_BARO:
            t_us, pa, tc = struct.unpack("<Qff", p)
            alt = 44330.0 * (1 - (pa / 100 / P0_HPA) ** 0.1903)
            baro = (pa / 100, tc, alt)
            w.row("baro", ["t_us", "pressure_hpa", "temp_c", "pressure_alt_m"],
                  [t_us, f"{pa / 100:.3f}", f"{tc:.2f}", f"{alt:.2f}"])
        elif t == puck.MSG_MAG:
            t_us, x, y, z, ovl = struct.unpack("<QfffB", p)
            win.mag = (x, y, z)
            w.row("mag", ["t_us", "x_ut", "y_ut", "z_ut", "strength_ut", "overflow"],
                  [t_us, f"{x:.2f}", f"{y:.2f}", f"{z:.2f}", f"{math.sqrt(x * x + y * y + z * z):.2f}", ovl])
        elif t == puck.MSG_ATT:
            t_us, hdg, acc, pitch, roll, rate, bias, src, still = struct.unpack("<Q6fBB", p)
            win.heading = (hdg, acc, puck.ATT_SOURCES[src] if src < 3 else src) if src else None
            w.row("att", ["t_us", "heading_deg", "heading_acc_deg", "source", "stationary", "pitch_deg", "roll_deg",
                          "yaw_rate_dps", "gyro_bias_dps"],
                  [t_us, "" if src == 0 else f"{hdg:.2f}", "" if src == 0 else f"{acc:.2f}",
                   puck.ATT_SOURCES[src] if src < 3 else src, still, f"{pitch:.2f}", f"{roll:.2f}", f"{rate:.3f}",
                   f"{bias:.4f}"])
        elif t == puck.MSG_TIMESYNC:
            sent_ns, dev_us = struct.unpack("<QQ", p)
            if not 0 < host_ns - sent_ns < 5_000_000_000:
                continue  # another client's ping (the C3 sends replies to everyone)
            w.row("timesync", ["host_sent_ns", "host_received_ns", "t_us"], [sent_ns, host_ns, dev_us])
        elif t == puck.MSG_STATUS:
            v = struct.unpack("<Q9IHHBBIB", p)
            keys = ["t_us", "flags", "gps_baud", "imu_samples", "imu_gaps", "ubx_frames", "ubx_errors", "link_rx",
                    "link_err", "tx_drops", "vbat_mv", "imu_hz", "reset", "fw", "fault_pc", "wdg_cp"]
            w.row("status", keys, list(v))
        elif t == puck.MSG_UBX and len(p) >= 10:
            t_us = struct.unpack_from("<Q", p)[0]
            cls, id_, body = p[8], p[9], p[10:]
            if (cls, id_) == (0x01, 0x07) and len(body) >= 78:
                v = pvt_fields(body)
                utc = pvt_utc(v)
                w.row("pvt", ["t_us", "utc", "fix", "fix_ok", "numsv", "lat", "lon", "height_m", "hmsl_m",
                              "hacc_m", "vacc_m", "vel_n_m_s", "vel_e_m_s", "vel_d_m_s", "speed_m_s", "course_deg",
                              "sacc_m_s", "headacc_deg", "pdop", "tacc_ns"],
                      [t_us, utc.isoformat() if utc else "", v["fix"], v["flags"] & 1, v["numsv"],
                       f"{v['lat'] * 1e-7:.7f}", f"{v['lon'] * 1e-7:.7f}", v["height"] / 1e3, v["hmsl"] / 1e3,
                       v["hacc"] / 1e3, v["vacc"] / 1e3, v["veln"] / 1e3, v["vele"] / 1e3, v["veld"] / 1e3,
                       v["gspeed"] / 1e3, f"{v['headmot'] * 1e-5:.2f}", v["sacc"] / 1e3, f"{v['headacc'] * 1e-5:.2f}",
                       v["pdop"] / 100, v["tacc"]])
                if utc and v["flags"] & 1 and v["fix"] in (2, 3, 4):
                    t0 = t0 or utc
                    points.append(trkpt(v, utc, t_us, baro, win))
                    win.reset()
            elif (cls, id_) == (0x01, 0x35) and len(body) >= 8:
                for i in range(body[5]):
                    sat = body[8 + 12 * i: 20 + 12 * i]
                    if len(sat) < 12:
                        break
                    flags = struct.unpack_from("<I", sat, 8)[0]
                    w.row("sat", ["t_us", "gnss", "sv", "cno_dbhz", "elev_deg", "azim_deg", "used", "quality"],
                          [t_us, GNSS_NAMES.get(sat[0], sat[0]), sat[1], sat[2], struct.unpack("b", sat[3:4])[0],
                           struct.unpack_from("<h", sat, 4)[0], int(bool(flags & 0x08)), flags & 0x07])

    written = w.close()
    gpx = base + ".gpx"
    with open(gpx, "w") as f:
        f.write(gpx_document(os.path.basename(base), t0, points))
    print(f"{gpx}: {len(points)} track points")
    for name in written:
        print(name)


def trkpt(v, utc, t_us, baro, win):
    ext = [
        f"<puck:t_us>{t_us}</puck:t_us>",
        f"<puck:speed>{v['gspeed'] / 1e3:.3f}</puck:speed>",
        f"<puck:course>{v['headmot'] * 1e-5:.2f}</puck:course>",
        f"<puck:hacc>{v['hacc'] / 1e3:.2f}</puck:hacc>",
        f"<puck:vacc>{v['vacc'] / 1e3:.2f}</puck:vacc>",
        f"<puck:vspeed>{-v['veld'] / 1e3:.3f}</puck:vspeed>",
    ]
    if baro:
        ext += [f"<puck:pressure>{baro[0]:.3f}</puck:pressure>", f"<puck:temp>{baro[1]:.2f}</puck:temp>",
                f"<puck:baroalt>{baro[2]:.2f}</puck:baroalt>"]
    att = win.attitude()
    if att:
        ext += [f"<puck:pitch>{att[0]:.2f}</puck:pitch>", f"<puck:roll>{att[1]:.2f}</puck:roll>",
                f"<puck:yawrate>{att[2]:.3f}</puck:yawrate>"]
    if win.heading:
        ext += [f"<puck:heading>{win.heading[0]:.2f}</puck:heading>",
                f"<puck:headingacc>{win.heading[1]:.2f}</puck:headingacc>",
                f"<puck:headingsrc>{win.heading[2]}</puck:headingsrc>"]
    if win.mag:
        ext += [f"<puck:mag>{win.mag[0]:.2f} {win.mag[1]:.2f} {win.mag[2]:.2f}</puck:mag>"]
    fix = {2: "2d", 3: "3d", 4: "3d"}[v["fix"]]
    stamp = utc.strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"
    return (f'<trkpt lat="{v["lat"] * 1e-7:.7f}" lon="{v["lon"] * 1e-7:.7f}">'
            f"<ele>{v['hmsl'] / 1e3:.2f}</ele><time>{stamp}</time>"
            f"<fix>{fix}</fix><sat>{v['numsv']}</sat><pdop>{v['pdop'] / 100:.2f}</pdop>"
            f"<extensions><gpxtpx:TrackPointExtension><gpxtpx:speed>{v['gspeed'] / 1e3:.3f}</gpxtpx:speed>"
            f"<gpxtpx:course>{v['headmot'] * 1e-5:.2f}</gpxtpx:course></gpxtpx:TrackPointExtension>"
            f"{''.join(ext)}</extensions></trkpt>")


def gpx_document(name, t0, points):
    when = f"<time>{t0.strftime('%Y-%m-%dT%H:%M:%SZ')}</time>" if t0 else ""
    return ('<?xml version="1.0" encoding="UTF-8"?>\n'
            '<gpx version="1.1" creator="puck record.py" xmlns="http://www.topografix.com/GPX/1/1"\n'
            ' xmlns:gpxtpx="http://www.garmin.com/xmlschemas/TrackPointExtension/v2"\n'
            ' xmlns:puck="https://github.com/nemanjan00/puck/gpx/1">\n'
            f"<metadata><name>{escape(name)}</name>{when}</metadata>\n"
            f"<trk><name>{escape(name)}</name><trkseg>\n"
            + "\n".join(points)
            + "\n</trkseg></trk>\n</gpx>\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("record", help="record until Ctrl-C, then export")
    g = r.add_mutually_exclusive_group(required=True)
    g.add_argument("--usb", help="STM32 USB CDC port")
    g.add_argument("--udp", help="puck address")
    r.add_argument("-o", "--output", help="file name (default puck-<date>-<time>)")
    e = sub.add_parser("export", help="write GPX and CSV from a .puck file")
    e.add_argument("file")
    args = ap.parse_args()
    if args.cmd == "record":
        record(args)
    else:
        export(args.file)


if __name__ == "__main__":
    main()
