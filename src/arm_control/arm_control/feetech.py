"""
Talking to Feetech STS3215 serial bus servos (the SO-101's motors), over a
USB serial adapter (e.g. the Waveshare bus servo board), at 1 Mbaud.

Every message is a small packet:

    0xFF 0xFF  ID  LENGTH  INSTRUCTION  PARAMETERS...  CHECKSUM
    LENGTH   = number of parameters + 2
    CHECKSUM = ~(ID + LENGTH + INSTRUCTION + sum(PARAMETERS)) & 0xFF

and a servo answers with 0xFF 0xFF ID LENGTH ERROR DATA... CHECKSUM.
Each servo is a little table of numbered registers; the ones used here
(the same addresses LeRobot uses for the STS series):

    40  torque enable (1 byte)     41  acceleration (1)
    42  goal position (2, 0..4095 = one turn, little-endian)
    56  present position (2)       62  voltage (1, 0.1 V)   63  temperature (1, degC)

    bus = Bus("/dev/ttyACM0")
    bus.ping(1); bus.write(1, TORQUE, [1]); bus.sync_write(GOAL_POSITION, {1: 2048, 2: 1900})
    bus.read_position(1)  -> 2047
"""
import struct
import time
from typing import Dict, Iterable, List, Optional

PING, READ, WRITE, SYNC_WRITE = 0x01, 0x02, 0x03, 0x83
TORQUE, ACCELERATION, GOAL_POSITION, PRESENT_POSITION, VOLTAGE, TEMPERATURE = 40, 41, 42, 56, 62, 63
TICKS_PER_TURN = 4096


def checksum(body: Iterable[int]) -> int:
    return (~sum(body)) & 0xFF


def packet(servo_id: int, instruction: int, params: List[int]) -> bytes:
    body = [servo_id, len(params) + 2, instruction, *params]
    return bytes([0xFF, 0xFF, *body, checksum(body)])


class BusError(IOError):
    pass


class Bus:
    def __init__(self, port: str, baud: int = 1_000_000, timeout: float = 0.05, serial_obj=None):
        if serial_obj is None:
            import serial  # pyserial (python3-serial)

            serial_obj = serial.Serial(port, baud, timeout=timeout)
        self.s = serial_obj

    def close(self):
        self.s.close()

    def _send(self, data: bytes):
        self.s.reset_input_buffer()
        self.s.write(data)

    def _reply(self, servo_id: int) -> bytes:
        """Read one status packet from servo_id; returns its data bytes."""
        head = self.s.read(4)
        while len(head) == 4 and head[:2] != b"\xff\xff":  # resync on noise
            head = head[1:] + self.s.read(1)
        if len(head) < 4:
            raise BusError(f"servo {servo_id}: no answer (check the power, the cable and the ID)")
        sid, length = head[2], head[3]
        rest = self.s.read(length)
        if len(rest) < length:
            raise BusError(f"servo {servo_id}: answer cut short")
        error, data, chk = rest[0], rest[1:-1], rest[-1]
        if checksum([sid, length, error, *data]) != chk:
            raise BusError(f"servo {servo_id}: garbled answer (checksum)")
        if sid != servo_id:
            raise BusError(f"expected servo {servo_id}, servo {sid} answered")
        if error:
            raise BusError(f"servo {servo_id} reports error flags {error:#04x} (overload / overheating / voltage?)")
        return bytes(data)

    def ping(self, servo_id: int) -> bool:
        self._send(packet(servo_id, PING, []))
        try:
            self._reply(servo_id)
            return True
        except BusError:
            return False

    def read(self, servo_id: int, address: int, n: int) -> bytes:
        self._send(packet(servo_id, READ, [address, n]))
        return self._reply(servo_id)

    def write(self, servo_id: int, address: int, data: List[int]):
        self._send(packet(servo_id, WRITE, [address, *data]))
        self._reply(servo_id)

    def sync_write(self, address: int, values: Dict[int, int], nbytes: int = 2):
        """The same register on many servos in one packet (no answers): how all joints move together."""
        params = [address, nbytes]
        for sid, v in values.items():
            params += [sid, *struct.pack("<H" if nbytes == 2 else "<B", int(v))]
        self._send(packet(0xFE, SYNC_WRITE, params))  # 0xFE = everyone

    def read_position(self, servo_id: int) -> int:
        return struct.unpack("<H", self.read(servo_id, PRESENT_POSITION, 2))[0] & 0x0FFF

    def torque(self, ids: Iterable[int], on: bool):
        for sid in ids:
            self.write(sid, TORQUE, [1 if on else 0])


class FakeServos:
    """
    Pretend STS3215s on the other end of a serial line, for testing without
    hardware: they answer PING / READ / WRITE and obey SYNC_WRITE, and each
    one's position moves towards its goal at a set speed.
    """

    def __init__(self, ids=(1, 2, 3, 4, 5, 6), speed_ticks_per_s: float = 3000.0):
        self.regs = {i: bytearray(80) for i in ids}
        for i in ids:
            self.regs[i][PRESENT_POSITION:PRESENT_POSITION + 2] = struct.pack("<H", 2048)
            self.regs[i][GOAL_POSITION:GOAL_POSITION + 2] = struct.pack("<H", 2048)
            self.regs[i][VOLTAGE], self.regs[i][TEMPERATURE] = 120, 31
        self.speed, self._t = speed_ticks_per_s, time.monotonic()
        self.out = bytearray()  # bytes for the host to read
        self.inbuf = bytearray()

    # --- pyserial-like interface (so Bus can talk to it directly)
    def reset_input_buffer(self):
        self.out.clear()

    def write(self, data: bytes):
        self.inbuf += data
        self._process()

    def read(self, n: int) -> bytes:
        self._advance()
        chunk, self.out = bytes(self.out[:n]), self.out[n:]
        return chunk

    def close(self):
        pass

    # --- the servos
    def _advance(self):
        now = time.monotonic()
        step, self._t = (now - self._t) * self.speed, now
        for r in self.regs.values():
            if not r[TORQUE]:
                continue
            pos = struct.unpack("<H", r[PRESENT_POSITION:PRESENT_POSITION + 2])[0]
            goal = struct.unpack("<H", r[GOAL_POSITION:GOAL_POSITION + 2])[0]
            pos = goal if abs(goal - pos) <= step else pos + int(step if goal > pos else -step)
            r[PRESENT_POSITION:PRESENT_POSITION + 2] = struct.pack("<H", pos)

    def _status(self, sid, data=b""):
        body = [sid, len(data) + 2, 0, *data]
        self.out += bytes([0xFF, 0xFF, *body, checksum(body)])

    def _process(self):
        self._advance()
        while len(self.inbuf) >= 6:
            if self.inbuf[:2] != b"\xff\xff":
                del self.inbuf[0]
                continue
            sid, length = self.inbuf[2], self.inbuf[3]
            if len(self.inbuf) < 4 + length:
                return
            instr, params, chk = self.inbuf[4], self.inbuf[5:3 + length], self.inbuf[3 + length]
            del self.inbuf[:4 + length]
            if checksum([sid, length, instr, *params]) != chk:
                continue
            if instr == SYNC_WRITE:
                addr, n = params[0], params[1]
                for k in range(2, len(params), n + 1):
                    if params[k] in self.regs:
                        self.regs[params[k]][addr:addr + n] = params[k + 1:k + 1 + n]
            elif sid in self.regs:
                if instr == PING:
                    self._status(sid)
                elif instr == READ:
                    self._status(sid, bytes(self.regs[sid][params[0]:params[0] + params[1]]))
                elif instr == WRITE:
                    self.regs[sid][params[0]:params[0] + len(params) - 1] = params[1:]
                    self._status(sid)
