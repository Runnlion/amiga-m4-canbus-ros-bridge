#!/usr/bin/env python3
"""Connection test for M4 CAN bridge.

Connects to the M4 data port, collects data for a few seconds,
validates all message types, and prints a report.

Usage:
    python connection_test.py [/dev/ttyACM1]
"""
import sys
import time
from struct import unpack

import serial

from amiga_bridge.protocol import (
    MSG_VEHICLE, MSG_MOTORS, MSG_PENDANT, MSG_HEARTBEAT,
    MSG_NAMES, STATE_NAMES, NODE_NAMES,
    xor_checksum, find_m4_data_port, find_m4_port_info,
)

COLLECT_SECONDS = 5


def main():
    # --- Connect ---
    if len(sys.argv) >= 2:
        port = sys.argv[1]
        port_infos = []
    else:
        port, port_infos = find_m4_port_info()
        if port is None:
            print("FAIL: No M4 CAN bridge found. Check USB connection.")
            print("      Specify port manually: python connection_test.py /dev/ttyACM1")
            sys.exit(1)
        print(f"Auto-detected: {port}")
        for pi in port_infos:
            print(f"  {pi.device}  VID:0x{pi.vid:04X}  PID:0x{pi.pid:04X}  serial:{pi.serial_number}  loc:{pi.location}")

    print(f"Connecting to {port} ...")
    try:
        ser = serial.Serial(port, 115200, timeout=0.01)
    except serial.SerialException as e:
        print(f"FAIL: Cannot open {port}: {e}")
        sys.exit(1)
    print(f"Connected. Collecting data for {COLLECT_SECONDS}s ...\n")

    # --- Collect ---
    buf = bytearray()
    counts = {MSG_VEHICLE: 0, MSG_MOTORS: 0, MSG_PENDANT: 0, MSG_HEARTBEAT: 0}
    errors = {MSG_VEHICLE: 0, MSG_MOTORS: 0, MSG_PENDANT: 0, MSG_HEARTBEAT: 0}
    last_vehicle = None
    last_motors = None
    last_pendant = None
    heartbeats = {}
    checksum_errors = 0
    unknown_types = 0
    total_bytes = 0
    t0 = time.time()

    while time.time() - t0 < COLLECT_SECONDS:
        raw = ser.read(256)
        if raw:
            total_bytes += len(raw)
            buf.extend(raw)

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
                checksum_errors += 1
                del buf[:2]
                continue
            msg_type = buf[2]
            payload = bytes(buf[4 : 4 + length])
            del buf[:total]

            if msg_type == MSG_VEHICLE and len(payload) == 8:
                try:
                    state, spd, ang, pto, hbr, soc = unpack("<BhhBBB", payload)
                    last_vehicle = {
                        "state": state, "speed": spd / 1000.0, "ang_rate": ang / 1000.0,
                        "pto": pto, "hbridge": hbr, "soc": soc,
                    }
                    counts[MSG_VEHICLE] += 1
                except Exception:
                    errors[MSG_VEHICLE] += 1

            elif msg_type == MSG_MOTORS and len(payload) == 8:
                try:
                    a, b, c, d = unpack("<hhhh", payload)
                    last_motors = {"a": a, "b": b, "c": c, "d": d}
                    counts[MSG_MOTORS] += 1
                except Exception:
                    errors[MSG_MOTORS] += 1

            elif msg_type == MSG_PENDANT and len(payload) == 8:
                try:
                    x, y, btn = unpack("<hhI", payload)
                    last_pendant = {"x": x / 32767.0, "y": y / 32767.0, "buttons": btn}
                    counts[MSG_PENDANT] += 1
                except Exception:
                    errors[MSG_PENDANT] += 1

            elif msg_type == MSG_HEARTBEAT and len(payload) == 6:
                try:
                    nid, nstate, ticks = unpack("<BBI", payload)
                    heartbeats[nid] = {"state": nstate, "ticks": ticks}
                    counts[MSG_HEARTBEAT] += 1
                except Exception:
                    errors[MSG_HEARTBEAT] += 1
            else:
                unknown_types += 1

    ser.close()
    elapsed = time.time() - t0

    # --- Report ---
    print("=" * 60)
    print("  Amiga M4 CAN Bridge - Connection Test Report")
    print("=" * 60)
    print(f"  Port:           {port}")
    print(f"  Duration:       {elapsed:.1f}s")
    print(f"  Bytes received: {total_bytes}")
    print()

    # Frame stats
    total_frames = sum(counts.values())
    print("--- Frame Statistics ---")
    print(f"  Total frames:     {total_frames}")
    print(f"  Checksum errors:  {checksum_errors}")
    print(f"  Unknown types:    {unknown_types}")
    print()

    # Per message type
    print("--- Message Rates ---")
    for mt in [MSG_VEHICLE, MSG_MOTORS, MSG_PENDANT, MSG_HEARTBEAT]:
        name = MSG_NAMES[mt]
        cnt = counts[mt]
        hz = cnt / elapsed if elapsed > 0 else 0
        err = errors[mt]
        status = "OK" if cnt > 0 and err == 0 else ("PARSE_ERR" if err > 0 else "NO_DATA")
        print(f"  {name:<12s}  rx: {cnt:>5d}  ({hz:>6.1f} Hz)  errors: {err}  [{status}]")
    print()

    # Vehicle data
    print("--- Vehicle (last sample) ---")
    if last_vehicle:
        sname = STATE_NAMES.get(last_vehicle["state"], str(last_vehicle["state"]))
        print(f"  state:    {sname} ({last_vehicle['state']})")
        print(f"  speed:    {last_vehicle['speed']:+.3f} m/s")
        print(f"  ang_rate: {last_vehicle['ang_rate']:+.3f} rad/s")
        print(f"  pto:      0x{last_vehicle['pto']:02x}")
        print(f"  hbridge:  0x{last_vehicle['hbridge']:02x}")
        print(f"  soc:      {last_vehicle['soc']}%")
    else:
        print("  (no data)")
    print()

    # Motors
    print("--- Motors (last sample) ---")
    if last_motors:
        print(f"  A: {last_motors['a']:+d}  B: {last_motors['b']:+d}  C: {last_motors['c']:+d}  D: {last_motors['d']:+d}  rpm")
    else:
        print("  (no data)")
    print()

    # Pendant
    print("--- Pendant (last sample) ---")
    if last_pendant:
        print(f"  x: {last_pendant['x']:+.3f}  y: {last_pendant['y']:+.3f}  buttons: 0x{last_pendant['buttons']:x}")
    else:
        print("  (no data)")
    print()

    # Heartbeats
    print("--- Heartbeats ---")
    if heartbeats:
        for nid in sorted(heartbeats):
            hb = heartbeats[nid]
            name = NODE_NAMES.get(nid, f"0x{nid:x}")
            print(f"  {name:<12s}  state: {hb['state']}  ticks: {hb['ticks']}")
    else:
        print("  (no data)")
    print()

    # Summary
    print("=" * 60)
    all_ok = (
        counts[MSG_VEHICLE] > 0
        and counts[MSG_MOTORS] > 0
        and counts[MSG_HEARTBEAT] > 0
        and checksum_errors == 0
        and sum(errors.values()) == 0
    )
    if all_ok:
        print("  RESULT: ALL PASS")
    else:
        fails = []
        if counts[MSG_VEHICLE] == 0:
            fails.append("no VEHICLE data")
        if counts[MSG_MOTORS] == 0:
            fails.append("no MOTORS data")
        if counts[MSG_HEARTBEAT] == 0:
            fails.append("no HEARTBEAT data")
        if checksum_errors > 0:
            fails.append(f"{checksum_errors} checksum errors")
        if sum(errors.values()) > 0:
            fails.append(f"{sum(errors.values())} parse errors")
        print(f"  RESULT: ISSUES FOUND - {', '.join(fails)}")
        if counts[MSG_PENDANT] == 0:
            print("  NOTE:   PENDANT has no data (normal if pendant not connected or 1Hz not reached)")
    print("=" * 60)


if __name__ == "__main__":
    main()
