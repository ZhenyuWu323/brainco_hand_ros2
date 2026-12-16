"""A Revo 2 hand with touch sensors on a CAN FD capable SocketCAN interface, with faults on request.

Usage: fake_hand.py <interface> <slave id>

Prints `ready`, then takes one JSON object per line on standard input, with any of the `Faults` fields.
"""

import dataclasses
import json
import random
import select
import socket
import struct
import sys
import time

CAN_FRAME = struct.Struct("=IBBBB64s")
CAN_SIZES = (*range(9), 12, 16, 20, 24, 32, 48, 64)
EXTENDED = 0x80000000
CAN_RAW_FD_FRAMES = 5
FINGER_SPEED = 1300.0  # 0.1 degree per second
NO_DIRECTION = 0xFFFF
MOTOR_CURRENTS = (4, -99, 16, 20, 20, 1)  # mA, thumb flexion, thumb rotation, index to pinky


@dataclasses.dataclass
class Faults:
    """What the hand does wrong, and what its surroundings do to it."""

    damaged: float = 0.0
    """Share of the answers with one wrong bit."""
    silent: bool = False
    """No answer to anything."""
    touch_silent: bool = False
    """No answer to reads of the touch sensors."""
    press: tuple = (0, 0, 0, 0, 0)
    """Normal force on thumb, index, middle, ring, pinky, 0.01 N."""
    moved_to: int = None
    """Puts every joint here, 0.1 degree, as after a reset of the hand."""


def crc16(data):
    """Modbus checksum of `data`."""
    value = 0xFFFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0xA001 if value & 1 else 0)
    return value


class Hand:
    """The hand's registers and the motion of its six joints."""

    def __init__(self):
        self.registers = {901: 2, 937: 1, 970: 1, **{4000 + i: 1 for i in range(5)}}
        self._set_text(3000, "1.0.22.U")
        self._set_text(3010, "BCXTL0000J0000000")
        self.positions = [0.0] * 6
        self.goals = [0.0] * 6
        self._updated = time.monotonic()
        self._touch_updates = 0

    def _set_text(self, address, text):
        words = struct.unpack(">10H", text.encode().ljust(20, b"\0"))
        self.registers.update({address + i: word for i, word in enumerate(words)})

    def update(self, press):
        """Move the joints towards their goals and refresh the registers that are read."""
        now = time.monotonic()
        step = FINGER_SPEED * (now - self._updated)
        self._updated = now
        for i in range(6):
            self.positions[i] += max(-step, min(step, self.goals[i] - self.positions[i]))
            self.registers[2000 + i] = round(self.positions[i])
            self.registers[2012 + i] = MOTOR_CURRENTS[i] & 0xFFFF
        self._touch_updates = (self._touch_updates + 1) & 0xFF
        for i, force in enumerate(press):
            proximity = force * 14000
            self.registers[4200 + 3 * i] = force
            self.registers[4201 + 3 * i] = force // 2
            self.registers[4202 + 3 * i] = 90 if force else NO_DIRECTION
            self.registers[4215 + 2 * i] = proximity >> 16
            self.registers[4216 + 2 * i] = proximity & 0xFFFF
            self.registers[4225 + i] = self._touch_updates << 8

    def answer(self, request):
        """Answer to a Modbus `request`, both without the checksum. None for other functions."""
        function, address = request[1], int.from_bytes(request[2:4], "big")
        if function in (3, 4):
            count = int.from_bytes(request[4:6], "big")
            words = [self.registers.get(address + i, 0) for i in range(count)]
            return request[:2] + bytes([2 * count]) + struct.pack(f">{count}H", *words)
        if function == 6:
            self.registers[address] = int.from_bytes(request[4:6], "big")
            return request[:6]
        if function == 16:
            count = int.from_bytes(request[4:6], "big")
            words = struct.unpack(f">{count}H", request[7:7 + 2 * count])
            self.registers.update({address + i: word for i, word in enumerate(words)})
            if 1000 <= address < 1100 and count >= 6:
                self.goals[:] = words[:6]
            return request[:6]
        return None


def main():
    interface, slave = sys.argv[1], int(sys.argv[2])
    bus = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    bus.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_FD_FRAMES, 1)
    bus.bind((interface,))
    hand, faults = Hand(), Faults()
    print("ready", flush=True)
    while True:
        readable = select.select([bus, sys.stdin], [], [])[0]
        if sys.stdin in readable:
            line = sys.stdin.readline()
            if not line:
                return
            faults = dataclasses.replace(faults, **json.loads(line))
            if faults.moved_to is not None:
                hand.positions[:] = hand.goals[:] = [float(faults.moved_to)] * 6
                faults.moved_to = None
        if bus not in readable:
            continue
        raw_id, _, _, _, _, data = CAN_FRAME.unpack(bus.recv(CAN_FRAME.size))
        identifier = raw_id & 0x1FFFFFFF
        request = data[:identifier & 0xFF]
        if identifier >> 16 != slave or crc16(request[:-2]) != int.from_bytes(request[-2:], "little"):
            continue
        hand.update(faults.press)
        body = hand.answer(request[:-2])
        is_touch = request[1] == 4 and request[2] == 4200 >> 8
        if body is None or faults.silent or (is_touch and faults.touch_silent):
            continue
        answer = bytearray(body + struct.pack("<H", crc16(body)))
        if random.random() < faults.damaged:
            answer[min(30, len(answer) - 3)] ^= 0x40
        size = next(size for size in CAN_SIZES if size >= len(answer))
        answer_id = (slave << 16) | (identifier & 0xFF00) | len(answer) | EXTENDED
        bus.send(CAN_FRAME.pack(answer_id, size, 1, 0, 0, bytes(answer)))


if __name__ == "__main__":
    main()
