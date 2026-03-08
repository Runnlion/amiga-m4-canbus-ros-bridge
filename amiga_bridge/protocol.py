"""Shared protocol constants and helpers for the M4 CAN bridge.

Frame format:
    [0xAA] [0x55] [type] [len] [payload...] [checksum]
    checksum = XOR of type, len, and all payload bytes

TX: M4 -> Host
    0x01 VEHICLE  <BhhBBB>  state speed*1000 ang_rate*1000 pto hbridge soc
    0x02 MOTORS   <hhhh>    a_rpm b_rpm c_rpm d_rpm
    0x03 PENDANT  <hhI>     x*32767 y*32767 buttons
    0x04 HEARTBEAT <BBI>    node_id node_state ticks_ms

RX: Host -> M4
    0x10 CMD      <Bhh>     state_req speed*1000 ang_rate*1000
"""
from struct import pack

import serial.tools.list_ports

# Message types
MSG_VEHICLE = 0x01
MSG_MOTORS = 0x02
MSG_PENDANT = 0x03
MSG_HEARTBEAT = 0x04
MSG_CMD = 0x10

# Display names
STATE_NAMES = {0: "BOOT", 1: "M_RDY", 2: "M_ACT", 3: "CC", 4: "A_RDY", 5: "A_ACT", 6: "ESTOP"}
NODE_NAMES = {0xA: "Motor_A", 0xB: "Motor_B", 0xC: "Motor_C", 0xD: "Motor_D", 0xE: "Dashboard", 0xF: "Pendant"}
MSG_NAMES = {MSG_VEHICLE: "VEHICLE", MSG_MOTORS: "MOTORS", MSG_PENDANT: "PENDANT", MSG_HEARTBEAT: "HEARTBEAT"}

# Known USB VIDs for CircuitPython boards used with Amiga
# Add more VIDs here if using non-Adafruit boards
KNOWN_VIDS = [
    0x239A,  # Adafruit (Feather M4 CAN, etc.)
]

# Known product strings (substring match, case-insensitive)
KNOWN_PRODUCTS = [
    "feather m4",
    "circuitpython",
]


def xor_checksum(data):
    c = 0
    for b in data:
        c ^= b
    return c & 0xFF


def frame_encode(msg_type, payload):
    """Encode: [0xAA][0x55][type][len][payload][checksum]"""
    inner = bytes([msg_type, len(payload)]) + payload
    return b"\xAA\x55" + inner + bytes([xor_checksum(inner)])


def send_cmd(ser, state_req, speed, ang_rate):
    """Send a control command to the M4."""
    payload = pack("<Bhh", state_req, int(speed * 1000), int(ang_rate * 1000))
    ser.write(frame_encode(MSG_CMD, payload))


def find_m4_ports():
    """Find all serial ports that look like an M4 CAN bridge.

    Matches by:
        1. USB VID in KNOWN_VIDS, or
        2. Product string containing a KNOWN_PRODUCTS substring

    Returns list of pyserial PortInfo objects, sorted by USB interface
    (console first, data last).
    """
    candidates = []
    for p in serial.tools.list_ports.comports():
        # Match by VID
        if p.vid is not None and p.vid in KNOWN_VIDS:
            candidates.append(p)
            continue
        # Match by product string
        product = (p.product or "").lower()
        if any(kw in product for kw in KNOWN_PRODUCTS):
            candidates.append(p)
            continue

    candidates.sort(key=lambda p: p.location or "")
    return candidates


def find_m4_data_port():
    """Auto-detect the M4 data serial port.

    When boot.py enables console+data, two CDC ports appear:
        interface 0 (if00) = console (REPL)
        interface 2 (if02) = data (binary protocol)

    Returns the data port device path, or None.
    """
    candidates = find_m4_ports()
    if not candidates:
        return None
    # Two ports: pick the data port (higher interface number)
    # One port: use it (boot.py might not be installed)
    return candidates[-1].device


def find_m4_port_info():
    """Return (data_port_path, port_info_list) for diagnostics."""
    candidates = find_m4_ports()
    if not candidates:
        return None, []
    port = candidates[-1].device
    return port, candidates
