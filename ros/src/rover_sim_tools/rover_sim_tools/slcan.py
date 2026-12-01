"""slcan (CANable / Lawicel ASCII) emulation and the rover drive ESC CAN protocol.

No ROS imports here, so this file is unit-testable on its own.

slcan, as python-can's ``slcan`` interface uses it (python-can 4.x):
  open serial port, sleep 2 s, "C\\r" (close), "S6\\r" (500 kbit/s), "O\\r" (open),
  then one "tIIILDD..\\r" per standard frame. Frames from the bus come back the same way.
  python-can never waits for acks; it ignores anything that is not a t/T/r/R line.

Drive ESC protocol (rover-2025 drive/scripts/driveCANCommunication.py), 11-bit ID:
  bit 10 sender (0 = master/Jetson, 1 = ESC reply)
  bit 9  action (0 = RUN, 1 = READ)
  bit 8  0 = multi (broadcast), 1 = single motor
  bit 7  0 = drive motor, 1 = steer motor
  bit 6-4 spec  RUN: 0 STOP, 1 ACK_FAULTS, 2 SPEED, 3 POSITION
               READ: 0 SPEED, 1 POSITION, 2 VOLTAGE, 3 CURRENT, 4 FAULTS, 5 STATE, 6 TEMP, 7 PING
  bit 3-0 node  0 RF_DRIVE, 1 LF_DRIVE, 2 LB_DRIVE, 3 RB_DRIVE,
                4 RF_STEER, 5 RB_STEER, 6 LB_STEER, 7 LF_STEER
  multi SPEED payload: 4 x int16 little endian, order [RF, LF, LB, RB]
  single payloads and ESC replies: float32 little endian in bytes 0..3
"""

import os
import select
import struct
import tty
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Tuple

CR = b"\r"
BEL = b"\x07"

BITRATES = {
    "S0": 10000, "S1": 20000, "S2": 50000, "S3": 100000, "S4": 125000,
    "S5": 250000, "S6": 500000, "S7": 750000, "S8": 1000000, "S9": 83300,
}

# --- drive ESC protocol --------------------------------------------------------------------
ACTION_RUN, ACTION_READ = 0, 1
RUN_STOP, RUN_ACK_FAULTS, RUN_SPEED, RUN_POSITION = 0, 1, 2, 3
READ_SPEED, READ_POSITION, READ_VOLTAGE, READ_CURRENT = 0, 1, 2, 3
READ_FAULTS, READ_STATE, READ_TEMPERATURE, READ_PING = 4, 5, 6, 7

DRIVE_NODES = ("RF", "LF", "LB", "RB")           # node ids 0..3 == multi-frame order
STEER_NODES = ("RF", "RB", "LB", "LF")           # node ids 4..7
# Team's drive_control_MQTT.py broadcast_speeds(): frame = [s0, s1, -s2, -s3]
TEAM_MQTT_SIGN_MAP = (1.0, 1.0, -1.0, -1.0)


@dataclass
class CanId:
    sender: int
    action: int
    single: int
    steer: int
    spec: int
    node: int

    @staticmethod
    def parse(can_id: int) -> "CanId":
        return CanId((can_id >> 10) & 1, (can_id >> 9) & 1, (can_id >> 8) & 1,
                     (can_id >> 7) & 1, (can_id >> 4) & 7, can_id & 0xF)

    def build(self) -> int:
        return ((self.sender & 1) << 10) | ((self.action & 1) << 9) | ((self.single & 1) << 8) \
            | ((self.steer & 1) << 7) | ((self.spec & 7) << 4) | (self.node & 0xF)


def build_can_id(action: int, single: int, steer: int, spec: int, node: int, sender: int = 0) -> int:
    return CanId(sender, action, single, steer, spec, node).build()


def encode_multi_speed(rpm: List[float]) -> bytes:
    """Exactly what the team's ESCInterface.send_multi_motor_speeds() puts in the frame."""
    return b"".join(struct.pack("<h", int(s)) for s in rpm)


def decode_multi_speed(data: bytes) -> Tuple[int, int, int, int]:
    if len(data) < 8:
        raise ValueError(f"multi speed frame needs 8 data bytes, got {len(data)}")
    return struct.unpack("<4h", bytes(data[:8]))


def slcan_frame(can_id: int, data: bytes) -> bytes:
    """Standard-ID data frame as an slcan line, e.g. t1238DEADBEEF00000000\\r."""
    return f"t{can_id:03X}{len(data):d}{bytes(data).hex().upper()}".encode() + CR


@dataclass
class DriveEvent:
    """What fake_esc tells the ROS side after decoding one frame."""
    kind: str                      # "speed", "stop", "single_speed", "steer", "ack_faults", "read", "other"
    raw: Tuple[float, ...] = ()    # raw values from the frame
    node: Optional[int] = None
    spec: Optional[int] = None
    steer: int = 0


class DriveEsc:
    """Decodes the team's drive ESC frames and builds the ESC replies."""

    def __init__(self, reply_value: Optional[Callable[[CanId], Optional[float]]] = None):
        # reply_value(CanId of the READ request) -> float reply, or None to stay silent
        self.reply_value = reply_value

    def handle(self, can_id: int, data: bytes) -> Tuple[DriveEvent, Optional[Tuple[int, bytes]]]:
        cid = CanId.parse(can_id)
        if cid.sender != 0:
            return DriveEvent("other", node=cid.node, spec=cid.spec), None

        if cid.action == ACTION_RUN:
            if cid.single == 0 and cid.steer == 0 and cid.spec == RUN_SPEED and len(data) >= 8:
                return DriveEvent("speed", raw=tuple(float(v) for v in decode_multi_speed(data))), None
            if cid.spec == RUN_STOP:
                if cid.single == 0:
                    return DriveEvent("stop", raw=(0.0, 0.0, 0.0, 0.0)), None
                return DriveEvent("single_stop", node=cid.node, steer=cid.steer), None
            if cid.spec == RUN_ACK_FAULTS:
                return DriveEvent("ack_faults", node=cid.node), None
            value = struct.unpack("<f", bytes(data[:4]))[0] if len(data) >= 4 else 0.0
            if cid.spec == RUN_SPEED and cid.single == 1 and cid.steer == 0:
                return DriveEvent("single_speed", raw=(value,), node=cid.node), None
            if cid.spec == RUN_POSITION and cid.steer == 1:
                return DriveEvent("steer", raw=(value,), node=cid.node, steer=1), None
            return DriveEvent("other", raw=(value,), node=cid.node, spec=cid.spec, steer=cid.steer), None

        # READ request -> ESC reply with sender bit set, same action/single/steer/spec/node
        reply = None
        if self.reply_value is not None:
            value = self.reply_value(cid)
            if value is not None:
                rid = CanId(1, cid.action, cid.single, cid.steer, cid.spec, cid.node).build()
                reply = (rid, struct.pack("<f", float(value)))
        return DriveEvent("read", node=cid.node, spec=cid.spec, steer=cid.steer), reply


@dataclass
class SlcanEmulator:
    """Byte-level CANable slcan emulator. feed() bytes from the host, get bytes to send back.

    on_frame(can_id, data, extended) -> Optional[(reply_id, reply_data)] is called per data frame.
    """
    on_frame: Callable[[int, bytes, bool], Optional[Tuple[int, bytes]]]
    tx_ack: bytes = CR              # CANable/Lawicel answer to a 't' line. b"z\r" is also valid.
    require_open: bool = True       # reject frames until "O" like the real adapter
    is_open: bool = False
    bitrate: Optional[int] = None
    listen_only: bool = False
    log: Callable[[str], None] = field(default=lambda s: None)
    _buf: bytearray = field(default_factory=bytearray)
    stats: dict = field(default_factory=lambda: {"lines": 0, "frames": 0, "errors": 0})

    def feed(self, chunk: bytes) -> bytes:
        out = bytearray()
        self._buf.extend(chunk)
        while True:
            idx = -1
            for i, b in enumerate(self._buf):
                if b in (0x0D, 0x0A):  # CR (and tolerate LF)
                    idx = i
                    break
            if idx < 0:
                if len(self._buf) > 256:  # garbage without terminator
                    self._buf.clear()
                break
            line = bytes(self._buf[:idx])
            del self._buf[:idx + 1]
            if not line:
                continue
            out.extend(self._line(line.decode("ascii", errors="replace")))
        return bytes(out)

    def _err(self, why: str) -> bytes:
        self.stats["errors"] += 1
        self.log(f"slcan error: {why}")
        return BEL

    def _line(self, s: str) -> bytes:
        self.stats["lines"] += 1
        c = s[0]
        if c == "S":
            if self.is_open:
                return self._err("S while channel open")
            if s[:2] not in BITRATES:
                return self._err(f"bad bitrate command {s!r}")
            self.bitrate = BITRATES[s[:2]]
            return CR
        if c == "s":
            return CR if not self.is_open else self._err("s while open")
        if c in ("O", "L"):
            self.is_open, self.listen_only = True, c == "L"
            return CR
        if c == "C":
            self.is_open = False
            return CR
        if c == "V":
            return b"V1013" + CR
        if c == "v":
            return b"v1013" + CR
        if c == "N":
            return b"NSIM1" + CR
        if c == "F":
            return b"F00" + CR
        if c in ("Z", "M", "m", "X", "W", "U", "Q"):
            return CR
        if c in ("t", "T", "r", "R"):
            return self._frame(s)
        return self._err(f"unknown command {s!r}")

    def _frame(self, s: str) -> bytes:
        if self.require_open and not self.is_open:
            return self._err(f"frame while channel closed: {s!r}")
        if self.listen_only:
            return self._err("frame in listen-only mode")
        extended = s[0] in ("T", "R")
        n = 8 if extended else 3
        try:
            can_id = int(s[1:1 + n], 16)
            dlc = int(s[1 + n])
            if dlc > 8:
                raise ValueError("dlc > 8")
            data = b""
            if s[0] in ("t", "T"):
                hexdata = s[2 + n:2 + n + 2 * dlc]
                if len(hexdata) != 2 * dlc:
                    raise ValueError("data shorter than dlc")
                data = bytes.fromhex(hexdata)
        except (ValueError, IndexError) as e:
            return self._err(f"malformed frame {s!r}: {e}")
        self.stats["frames"] += 1
        out = bytearray(self.tx_ack)
        if s[0] in ("t", "T"):
            reply = self.on_frame(can_id, data, extended)
            if reply is not None:
                out.extend(slcan_frame(reply[0], reply[1]))
        return bytes(out)


def make_pty(link_path: str):
    """Create a raw pty and point link_path at its slave. Returns (master_fd, slave_fd, slave_name).

    The slave stays open in this process so the port survives the client closing and reopening it.
    """
    master, slave = os.openpty()
    tty.setraw(slave)
    name = os.ttyname(slave)
    os.set_blocking(master, False)
    if os.path.islink(link_path) or os.path.exists(link_path):
        os.remove(link_path)
    os.symlink(name, link_path)
    return master, slave, name


def serve_pty(master: int, emu: "SlcanEmulator", stop, on_error=print):
    """Pump bytes between the pty master and the emulator until stop.is_set()."""
    while not stop.is_set():
        try:
            r, _, _ = select.select([master], [], [], 0.2)
            if not r:
                continue
            chunk = os.read(master, 4096)
        except BlockingIOError:
            continue
        except OSError as e:
            on_error(f"pty read failed: {e}")
            return
        if not chunk:
            continue
        out = emu.feed(chunk)
        if out:
            try:
                os.write(master, out)
            except BlockingIOError:
                pass  # nobody reads the replies; drop them like a full USB buffer
