#!/usr/bin/env python3
"""Host-side test script for the M4 serial protocol.

Usage:
    python host_test.py /dev/ttyACM1

The M4 exposes two serial ports after boot.py is installed:
    /dev/ttyACM0 - console (REPL)
    /dev/ttyACM1 - data (binary protocol)

This script reads and displays all diagnostic info in a dashboard view,
refreshing the screen every time new data arrives.
"""
import sys
import time
from struct import unpack

import serial

from amiga_bridge.protocol import (
    MSG_VEHICLE, MSG_MOTORS, MSG_PENDANT, MSG_HEARTBEAT,
    STATE_NAMES, NODE_NAMES,
    xor_checksum, find_m4_data_port,
)


class Dashboard:
    """Stores latest values from all message types."""

    def __init__(self):
        self.vehicle = None
        self.motors = None
        self.pendant = None
        self.heartbeats = {}
        self.msg_counts = {MSG_VEHICLE: 0, MSG_MOTORS: 0, MSG_PENDANT: 0, MSG_HEARTBEAT: 0}
        self.msg_hz = {MSG_VEHICLE: 0.0, MSG_MOTORS: 0.0, MSG_PENDANT: 0.0, MSG_HEARTBEAT: 0.0}
        self.msg_first_time = {}
        self.t0 = time.time()

    def _update_hz(self, msg_type):
        now = time.time()
        self.msg_counts[msg_type] += 1
        if msg_type not in self.msg_first_time:
            self.msg_first_time[msg_type] = now
        else:
            dt = now - self.msg_first_time[msg_type]
            if dt > 0:
                self.msg_hz[msg_type] = self.msg_counts[msg_type] / dt

    def update(self, msg_type, payload):
        if msg_type == MSG_VEHICLE and len(payload) == 8:
            state, spd, ang, pto, hbr, soc = unpack("<BhhBBB", payload)
            self.vehicle = {
                "state": state,
                "speed": spd / 1000.0,
                "ang_rate": ang / 1000.0,
                "pto": pto,
                "hbridge": hbr,
                "soc": soc,
                "time": time.time(),
            }
            self._update_hz(MSG_VEHICLE)

        elif msg_type == MSG_MOTORS and len(payload) == 8:
            a, b, c, d = unpack("<hhhh", payload)
            self.motors = {"a": a, "b": b, "c": c, "d": d, "time": time.time()}
            self._update_hz(MSG_MOTORS)

        elif msg_type == MSG_PENDANT and len(payload) == 8:
            x, y, btn = unpack("<hhI", payload)
            self.pendant = {"x": x / 32767.0, "y": y / 32767.0, "buttons": btn, "time": time.time()}
            self._update_hz(MSG_PENDANT)

        elif msg_type == MSG_HEARTBEAT and len(payload) == 6:
            nid, nstate, ticks = unpack("<BBI", payload)
            self.heartbeats[nid] = {"state": nstate, "ticks": ticks, "time": time.time()}
            self._update_hz(MSG_HEARTBEAT)

    def display(self):
        elapsed = time.time() - self.t0
        print("\033[2J\033[H", end="")
        print(f"=== Amiga M4 Protocol Monitor === (up: {elapsed:.0f}s)")
        print()

        # Vehicle
        print("-- VEHICLE ({:.1f}Hz) --  rx: {}".format(self.msg_hz[MSG_VEHICLE], self.msg_counts[MSG_VEHICLE]))
        v = self.vehicle
        if v:
            sname = STATE_NAMES.get(v["state"], v["state"])
            age = time.time() - v["time"]
            print(f"  state:    {sname}")
            print(f"  speed:    {v['speed']:+.3f} m/s")
            print(f"  ang_rate: {v['ang_rate']:+.3f} rad/s")
            print(f"  pto:      0x{v['pto']:x}")
            print(f"  hbridge:  0x{v['hbridge']:x}")
            print(f"  soc:      {v['soc']}%")
            print(f"  age:      {age*1000:.0f}ms")
        else:
            print("  (no data)")
        print()

        # Motors
        print("-- MOTORS ({:.1f}Hz) --  rx: {}".format(self.msg_hz[MSG_MOTORS], self.msg_counts[MSG_MOTORS]))
        m = self.motors
        if m:
            age = time.time() - m["time"]
            print(f"  A: {m['a']:+d}  B: {m['b']:+d}  C: {m['c']:+d}  D: {m['d']:+d}  rpm")
            print(f"  age: {age*1000:.0f}ms")
        else:
            print("  (no data)")
        print()

        # Pendant
        print("-- PENDANT ({:.1f}Hz) --  rx: {}".format(self.msg_hz[MSG_PENDANT], self.msg_counts[MSG_PENDANT]))
        p = self.pendant
        if p:
            age = time.time() - p["time"]
            print(f"  x: {p['x']:+.3f}  y: {p['y']:+.3f}  buttons: 0x{p['buttons']:x}")
            print(f"  age: {age*1000:.0f}ms")
        else:
            print("  (no data)")
        print()

        # Heartbeats
        print("-- HEARTBEATS ({:.1f}Hz) --  rx: {}".format(self.msg_hz[MSG_HEARTBEAT], self.msg_counts[MSG_HEARTBEAT]))
        if self.heartbeats:
            for nid in sorted(self.heartbeats):
                hb = self.heartbeats[nid]
                name = NODE_NAMES.get(nid, f"0x{nid:x}")
                age = time.time() - hb["time"]
                print(f"  {name:<10s}  state: {hb['state']}  ticks: {hb['ticks']}  age: {age*1000:.0f}ms")
        else:
            print("  (no data)")
        print()


def main():
    if len(sys.argv) >= 2:
        port = sys.argv[1]
    else:
        port = find_m4_data_port()
        if port is None:
            print("No M4 CAN bridge found. Specify port manually:")
            print("  python host_test.py /dev/ttyACM1")
            sys.exit(1)
        print(f"Auto-detected M4 data port: {port}")

    ser = serial.Serial(port, 115200, timeout=0.01)
    print(f"Connected to {port}")

    buf = bytearray()
    dash = Dashboard()
    last_display = 0

    try:
        while True:
            raw = ser.read(256)
            if raw:
                buf.extend(raw)

            parsed_any = False
            while len(buf) >= 5:
                idx = buf.find(b"\xAA\x55")
                if idx < 0:
                    buf.clear()
                    break
                if idx > 0:
                    del buf[:idx]
                if len(buf) < 4:
                    break
                length = buf[3]
                total = 4 + length + 1
                if len(buf) < total:
                    break
                chk = xor_checksum(buf[2 : 4 + length])
                if chk != buf[4 + length]:
                    del buf[:2]
                    continue
                msg_type = buf[2]
                payload = bytes(buf[4 : 4 + length])
                del buf[:total]
                dash.update(msg_type, payload)
                parsed_any = True

            # Refresh display at most 2Hz to avoid flicker
            now = time.time()
            if parsed_any and now - last_display > 0.5:
                dash.display()
                last_display = now

    except KeyboardInterrupt:
        print("\nDone.")
    finally:
        ser.close()


if __name__ == "__main__":
    main()
