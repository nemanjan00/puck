#!/usr/bin/env python3
"""Soak test: watch a puck over WiFi for hours and log what changes.

  soak.py 10.69.2.78 [--hours 12] [--csv soak.csv]

One CSV row a minute (STM32 + C3 health, UDP loss, GNSS), plus EVENT lines
on stdout the moment something happens: a restart of either chip, a fault,
errors going up, the puck going offline or coming back.
"""
import argparse
import csv
import json
import struct
import sys
import time
import urllib.request

sys.path.insert(0, __file__.rsplit("/", 1)[0])
import puck  # noqa: E402

ROW_S = 60
OFFLINE_S = 15


def c3_status(host):
    try:
        with urllib.request.urlopen(f"http://{host}/status", timeout=3) as r:
            return json.loads(r.read())
    except Exception:
        return None


def stm32_status(p):
    f = struct.unpack("<Q9IHHBBIB", p)
    keys = ["t", "flags", "gps_baud", "imu_samples", "imu_gaps", "ubx_frames", "ubx_errors", "link_rx",
            "link_err", "tx_drops", "vbat_mv", "imu_hz", "reset", "fw", "fault_pc", "wdg_cp"]
    return dict(zip(keys, f))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("host")
    ap.add_argument("--hours", type=float, default=12)
    ap.add_argument("--csv", default="soak.csv")
    args = ap.parse_args()

    class A:
        usb = None
        udp = args.host

    link = puck.Link(A)
    out = open(args.csv, "a", newline="")
    w = csv.writer(out)
    if out.tell() == 0:
        w.writerow(["time", "stm_uptime_s", "stm_fw", "flags", "imu_gaps", "ubx_errors", "link_err", "tx_drops",
                    "fault_pc", "wdg_cp", "c3_uptime_s", "c3_fw", "rssi", "free_heap", "udp_drops", "ws_drops",
                    "c3_link_errors", "udp_imu_loss_pct", "fix", "sv", "hacc_m"])

    def event(msg):
        print(time.strftime("%Y-%m-%d %H:%M:%S"), "EVENT", msg, flush=True)

    end = time.time() + args.hours * 3600
    next_ping = next_row = 0
    last_seen = time.time()
    offline = False
    stm = prev_stm = None
    pvt = None
    imu_n = 0
    imu_t0 = imu_t1 = None
    prev_c3 = None
    event(f"soak start, {args.hours} h, csv {args.csv}")

    while time.time() < end:
        now = time.time()
        if now >= next_ping:
            link.send(puck.CMD_TIMESYNC, struct.pack("<Q", time.monotonic_ns()))
            next_ping = now + 1
        for t, s, p in link.recv():
            last_seen = time.time()
            if offline:
                offline = False
                event("puck back online")
            if t == puck.MSG_IMU:
                ts = struct.unpack_from("<Q", p)[0]
                imu_n += 1
                imu_t0 = imu_t0 or ts
                imu_t1 = ts
            elif t == puck.MSG_STATUS:
                stm = stm32_status(p)
                if prev_stm:
                    if stm["t"] < prev_stm["t"]:
                        event(f"STM32 restarted: reset cause {stm['reset']:#x}, fault_pc {stm['fault_pc']:#x}, "
                              f"watchdog step {stm['wdg_cp']}")
                    else:
                        for k in ("imu_gaps", "ubx_errors", "link_err", "tx_drops"):
                            if stm[k] > prev_stm[k]:
                                event(f"STM32 {k} {prev_stm[k]} -> {stm[k]}")
                        if stm["flags"] != prev_stm["flags"]:
                            event(f"STM32 flags {prev_stm['flags']:#x} -> {stm['flags']:#x}")
                prev_stm = stm
            elif t == puck.MSG_UBX and p[8] == 0x01 and p[9] == 0x07 and len(p) >= 10 + 92:
                b = p[10:]
                pvt = (b[20], b[23], struct.unpack_from("<I", b, 40)[0] / 1000)

        if not offline and time.time() - last_seen > OFFLINE_S:
            offline = True
            event(f"puck OFFLINE (nothing for {OFFLINE_S} s)")

        if time.time() >= next_row:
            next_row = time.time() + ROW_S
            c3 = c3_status(args.host)
            if c3 and prev_c3:
                if c3["uptime_s"] < prev_c3["uptime_s"]:
                    event(f"C3 restarted (fw {c3['fw']}, reset reason {c3.get('reset_reason', '?')})")
                elif c3.get("wifi_disconnects", 0) > prev_c3.get("wifi_disconnects", 0):
                    event(f"C3 WiFi dropped {c3['wifi_disconnects'] - prev_c3.get('wifi_disconnects', 0)}x, "
                          f"last reason {c3['wifi_last_reason']}")
                elif c3["free_heap"] < prev_c3["free_heap"] - 8192:
                    event(f"C3 free heap {prev_c3['free_heap']} -> {c3['free_heap']}")
            if c3:
                prev_c3 = c3
            loss = ""
            if imu_t0 and imu_t1 and imu_t1 > imu_t0:
                expected = (imu_t1 - imu_t0) / 1e6 * (stm["imu_hz"] if stm else 200)
                loss = round(100 * max(0.0, 1 - imu_n / expected), 2) if expected > 100 else ""
            imu_n, imu_t0, imu_t1 = 0, None, None
            g = lambda d, k: d.get(k, "") if d else ""
            w.writerow([time.strftime("%Y-%m-%d %H:%M:%S"),
                        round(stm["t"] / 1e6) if stm else "", g(stm, "fw"), f"{stm['flags']:#x}" if stm else "",
                        g(stm, "imu_gaps"), g(stm, "ubx_errors"), g(stm, "link_err"), g(stm, "tx_drops"),
                        f"{stm['fault_pc']:#x}" if stm else "", g(stm, "wdg_cp"),
                        g(c3, "uptime_s"), g(c3, "fw"), g(c3, "rssi"), g(c3, "free_heap"), g(c3, "udp_drops"),
                        g(c3, "ws_drops"), g(c3, "link_rx_errors"), loss,
                        pvt[0] if pvt else "", pvt[1] if pvt else "", pvt[2] if pvt else ""])
            out.flush()
    event("soak end")


if __name__ == "__main__":
    main()
