# Copyright (c) farm-ng, inc.
#
# Licensed under the Amiga Development Kit License (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://github.com/farm-ng/amiga-dev-kit/blob/main/LICENSE
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# ============================================================
# Serial Protocol (on usb_cdc.data port)
#
# Frame format:
#   [0xAA] [0x55] [type] [len] [payload...] [checksum]
#   checksum = XOR of type, len, and all payload bytes
#
# TX: M4 -> Host (50Hz vehicle, 1Hz diagnostics)
#   0x01 VEHICLE  <BhhBBB>  state speed*1000 ang_rate*1000 pto hbridge soc   (8 bytes)
#   0x02 MOTORS   <hhhh>    a_rpm b_rpm c_rpm d_rpm                          (8 bytes)
#   0x03 PENDANT  <hhI>     x*32767 y*32767 buttons                          (8 bytes)
#   0x04 HEARTBEAT <BBI>    node_id node_state ticks_ms                      (6 bytes)
#
# RX: Host -> M4
#   0x10 CMD      <Bhh>     state_req speed*1000 ang_rate*1000               (5 bytes)
# ============================================================

from struct import pack
from struct import unpack

from canio import Message
from farm_ng.utils.cobid import CanOpenObject
from farm_ng.utils.main_loop import MainLoop
from farm_ng.utils.packet import AmigaControlState
from farm_ng.utils.packet import AmigaPdo2
from farm_ng.utils.packet import AmigaRpdo1
from farm_ng.utils.packet import AmigaTpdo1
from farm_ng.utils.packet import DASHBOARD_NODE_ID
from farm_ng.utils.packet import FarmngHeartbeat
from farm_ng.utils.packet import PendantState
from farm_ng.utils.ticks import TickRepeater

try:
    from usb_cdc import data as data_port
except ImportError:
    data_port = None

# Protocol message types
MSG_VEHICLE = 0x01
MSG_MOTORS = 0x02
MSG_PENDANT = 0x03
MSG_HEARTBEAT = 0x04
MSG_CMD = 0x10

MOTOR_IDS = {0xA: "A", 0xB: "B", 0xC: "C", 0xD: "D"}


# --- Protocol helpers ---

def _xor_checksum(data):
    c = 0
    for b in data:
        c ^= b
    return c & 0xFF


def frame_encode(msg_type, payload):
    """Encode: [0xAA][0x55][type][len][payload][checksum]"""
    inner = bytes([msg_type, len(payload)]) + payload
    return b"\xAA\x55" + inner + bytes([_xor_checksum(inner)])


def send_vehicle(port, t):
    port.write(frame_encode(MSG_VEHICLE, pack(
        "<BhhBBB", t.state, int(t.meas_speed * 1000), int(t.meas_ang_rate * 1000),
        t.pto_bits, t.hbridge_bits, t.soc,
    )))


def send_motors(port, m):
    port.write(frame_encode(MSG_MOTORS, pack("<hhhh", m.a_rpm, m.b_rpm, m.c_rpm, m.d_rpm)))


def send_pendant(port, p):
    port.write(frame_encode(MSG_PENDANT, pack("<hhI", int(p.x * 32767), int(p.y * 32767), p.buttons)))


def send_heartbeat(port, node_id, hb):
    port.write(frame_encode(MSG_HEARTBEAT, pack("<BBI", node_id, hb.node_state, hb.ticks_ms)))


class FrameParser:
    """Parses incoming binary frames from the host."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, raw):
        self.buf.extend(raw)

    def parse_one(self):
        """Try to parse one frame. Returns (msg_type, payload) or None."""
        while len(self.buf) >= 5:
            idx = -1
            for i in range(len(self.buf) - 1):
                if self.buf[i] == 0xAA and self.buf[i + 1] == 0x55:
                    idx = i
                    break
            if idx < 0:
                self.buf = bytearray()
                return None
            if idx > 0:
                self.buf = self.buf[idx:]
            if len(self.buf) < 4:
                return None
            length = self.buf[3]
            total = 4 + length + 1
            if len(self.buf) < total:
                return None
            chk = _xor_checksum(self.buf[2 : 4 + length])
            if chk != self.buf[4 + length]:
                self.buf = self.buf[2:]
                continue
            msg_type = self.buf[2]
            payload = bytes(self.buf[4 : 4 + length])
            self.buf = self.buf[total:]
            return (msg_type, payload)
        return None


# --- App ---

class CanBridgeApp:
    def __init__(self, main_loop: MainLoop, can, node_id) -> None:
        self.can = can
        self.node_id = node_id
        self.main_loop = main_loop

        # Disable all lib debug prints
        self.main_loop.show_debug = False
        self.main_loop.show_time = False
        self.main_loop.show_can_dts = False
        self.main_loop.show_can = False
        self.main_loop.show_mem = False

        # Serial data port
        self.data_port = data_port
        self.parser = FrameParser()

        # Timers
        self.cmd_repeater = TickRepeater(ticks_period_ms=20)          # 50Hz CAN send
        self.vehicle_tx_repeater = TickRepeater(ticks_period_ms=20)   # 50Hz vehicle TX
        self.motors_tx_repeater = TickRepeater(ticks_period_ms=20)    # 50Hz motors TX
        self.diag_tx_repeater = TickRepeater(ticks_period_ms=1000)    # 1Hz pendant/heartbeats

        # Control state
        self.cmd_speed = 0.0
        self.cmd_ang_rate = 0.0
        self.request_state = AmigaControlState.STATE_AUTO_READY

        # Decoded CAN data
        self.amiga_tpdo1 = None
        self.motor_rpms = None
        self.pendant = None
        self.heartbeats = {}

        self._register_message_handlers()

    def _register_message_handlers(self):
        h = self.main_loop.command_handlers
        h[CanOpenObject.TPDO1 | DASHBOARD_NODE_ID] = self._handle_vehicle
        h[AmigaPdo2.cob_id_rep | DASHBOARD_NODE_ID] = self._handle_motors
        h[CanOpenObject.TPDO1 | 0xF] = self._handle_pendant
        for nid in list(MOTOR_IDS.keys()) + [0xE, 0xF]:
            h[CanOpenObject.HEARTBEAT | nid] = self._handle_heartbeat

    def _handle_vehicle(self, message):
        self.amiga_tpdo1 = AmigaTpdo1.from_can_data(message.data)
        if self.amiga_tpdo1.state != AmigaControlState.STATE_AUTO_ACTIVE:
            self.cmd_speed = 0.0
            self.cmd_ang_rate = 0.0
            self.request_state = AmigaControlState.STATE_AUTO_READY

    def _handle_motors(self, message):
        self.motor_rpms = AmigaPdo2.from_can_data(message.data)

    def _handle_pendant(self, message):
        self.pendant = PendantState.from_can_data(message.data)

    def _handle_heartbeat(self, message):
        nid = message.id & 0x7F
        if len(message.data) == 8:
            hb = FarmngHeartbeat.from_can_data(message.data)
            self.heartbeats[nid] = hb

    def _protocol_read(self):
        if not self.data_port or self.data_port.in_waiting == 0:
            return
        self.parser.feed(self.data_port.read(self.data_port.in_waiting))
        while True:
            result = self.parser.parse_one()
            if result is None:
                break
            msg_type, payload = result
            if msg_type == MSG_CMD and len(payload) == 5:
                state_req, spd, ang = unpack("<Bhh", payload)
                self.request_state = state_req
                self.cmd_speed = spd / 1000.0
                self.cmd_ang_rate = ang / 1000.0

    def _protocol_send(self):
        if not self.data_port:
            return

        if self.vehicle_tx_repeater.check() and self.amiga_tpdo1:
            send_vehicle(self.data_port, self.amiga_tpdo1)

        if self.motors_tx_repeater.check() and self.motor_rpms:
            send_motors(self.data_port, self.motor_rpms)

        if self.diag_tx_repeater.check():
            if self.pendant:
                send_pendant(self.data_port, self.pendant)
            for nid, hb in self.heartbeats.items():
                send_heartbeat(self.data_port, nid, hb)

    def iter(self):
        self._protocol_read()

        if self.cmd_repeater.check():
            self.can.send(
                Message(
                    id=CanOpenObject.RPDO1 | DASHBOARD_NODE_ID,
                    data=AmigaRpdo1(
                        state_req=self.request_state,
                        cmd_speed=self.cmd_speed,
                        cmd_ang_rate=self.cmd_ang_rate,
                    ).encode(),
                )
            )

        self._protocol_send()


def main():
    MainLoop(AppClass=CanBridgeApp, has_display=False).loop()


main()
