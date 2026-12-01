"""fake_esc protocol tests: feed the exact frames the team's drive code produces.

Reference values are computed with the team's own formulas (copied below from rover-2025
drive/scripts/driveCANCommunication.py), so a change on either side shows up here.
Set TEAM_DRIVE_SCRIPTS=/path/to/rover-2025/drive/scripts to also run the team's real
DriveInterface against the emulated adapter.
"""

import os
import struct
import sys
import tempfile
import threading
import time

import pytest

from rover_sim_tools import slcan


# --- the team's formulas (driveCANCommunication.py), kept verbatim in spirit -------------
def team_build_custom_can_id(action, multi_single, drive_steer, spec, node_id):
    can_id = 0
    can_id |= (0 << 10)
    can_id |= ((action & 0x01) << 9)
    can_id |= ((multi_single & 0x01) << 8)
    can_id |= ((drive_steer & 0x01) << 7)
    can_id |= ((spec & 0x07) << 4)
    can_id |= (node_id & 0x0F)
    return can_id


def team_multi_speed_frame(speeds):
    data = bytearray(8)
    for i, speed in enumerate(speeds):
        struct.pack_into("<h", data, i * 2, int(speed))
    return team_build_custom_can_id(0, 0, 0, 2, 0), bytes(data)


def team_mqtt_broadcast(speeds):
    """drive_control_MQTT.py broadcast_speeds(): [s0, s1, -s2, -s3]."""
    return [speeds[0], speeds[1], -speeds[2], -speeds[3]]


def python_can_line(can_id, data):
    """What python-can's slcanBus.send() writes for a standard frame."""
    return (f"t{can_id:03X}{len(data):d}" + data.hex().upper()).encode() + b"\r"


# --- pure protocol -----------------------------------------------------------------------
def test_ids_match_team_layout():
    for args in [(0, 0, 0, 2, 0), (1, 1, 0, 0, 3), (0, 1, 1, 3, 4), (0, 1, 0, 1, 2)]:
        assert slcan.build_can_id(*args) == team_build_custom_can_id(*args)
    assert team_build_custom_can_id(0, 0, 0, 2, 0) == 0x020


def test_multi_speed_roundtrip_and_sign_map():
    logical = [800.0, 800.0, 800.0, 800.0]        # tank mode, both sticks full forward, gear 2
    frame_vals = team_mqtt_broadcast(logical)        # [800, 800, -800, -800] on the bus
    can_id, data = team_multi_speed_frame(frame_vals)
    assert data == slcan.encode_multi_speed(frame_vals)
    raw = slcan.decode_multi_speed(data)
    assert raw == (800, 800, -800, -800)
    corrected = [r * s for r, s in zip(raw, slcan.TEAM_MQTT_SIGN_MAP)]
    assert corrected == logical


def test_negative_and_extreme_int16():
    vals = [-32768, 32767, -1, 0]
    _, data = team_multi_speed_frame(vals)
    assert slcan.decode_multi_speed(data) == tuple(vals)


def _emulator(events):
    esc = slcan.DriveEsc(reply_value=lambda cid: 1234.5 if cid.spec == slcan.READ_SPEED else 24.0)

    def on_frame(can_id, data, ext):
        ev, reply = esc.handle(can_id, data)
        events.append(ev)
        return reply
    return slcan.SlcanEmulator(on_frame=on_frame)


def test_python_can_open_sequence_gets_cr_acks():
    emu = _emulator([])
    # python-can 4.x: C, S6, O (set_bitrate closes, sets, opens; then open() again)
    out = emu.feed(b"C\rS6\rO\rO\r")
    assert out == b"\r\r\r\r"
    assert emu.is_open and emu.bitrate == 500000


def test_frame_rejected_while_closed():
    emu = _emulator([])
    can_id, data = team_multi_speed_frame([1, 2, 3, 4])
    assert emu.feed(python_can_line(can_id, data)) == slcan.BEL


def test_bitrate_change_while_open_is_error():
    emu = _emulator([])
    emu.feed(b"S6\rO\r")
    assert emu.feed(b"S4\r") == slcan.BEL


def test_multi_speed_frame_decoded():
    events = []
    emu = _emulator(events)
    emu.feed(b"C\rS6\rO\r")
    can_id, data = team_multi_speed_frame(team_mqtt_broadcast([1000, -1000, -1000, 1000]))
    out = emu.feed(python_can_line(can_id, data))
    assert out == b"\r"
    assert events[-1].kind == "speed"
    assert events[-1].raw == (1000.0, -1000.0, 1000.0, -1000.0)


def test_split_and_coalesced_input():
    events = []
    emu = _emulator(events)
    emu.feed(b"S6\rO\r")
    can_id, data = team_multi_speed_frame([5, 6, 7, 8])
    line = python_can_line(can_id, data)
    two = line + line
    for i in range(0, len(two), 3):  # arrives in 3-byte pieces
        emu.feed(two[i:i + 3])
    assert [e.kind for e in events] == ["speed", "speed"]


def test_stop_ack_single_speed_and_steer():
    events = []
    emu = _emulator(events)
    emu.feed(b"S6\rO\r")
    f = lambda v: struct.pack("<f", v)  # noqa: E731
    # broadcast_multi_motor_stop: RUN, multi, drive, STOP
    emu.feed(python_can_line(team_build_custom_can_id(0, 0, 0, 0, 0), f(0.0)))
    # acknowledge_motor_fault(LB_DRIVE): RUN, single, drive, ACK
    emu.feed(python_can_line(team_build_custom_can_id(0, 1, 0, 1, 2), f(0.0)))
    # run_motor(LB_DRIVE, -1500): RUN, single, drive, SPEED, float
    emu.feed(python_can_line(team_build_custom_can_id(0, 1, 0, 2, 2), f(-1500.0)))
    # run_steer_motor_position(RF_STEER, 1.57): RUN, single, steer, POSITION
    emu.feed(python_can_line(team_build_custom_can_id(0, 1, 1, 3, 4), f(1.57)))
    kinds = [(e.kind, e.node) for e in events]
    assert kinds == [("stop", None), ("ack_faults", 2), ("single_speed", 2), ("steer", 4)]
    assert events[2].raw[0] == pytest.approx(-1500.0)
    assert events[3].raw[0] == pytest.approx(1.57, abs=1e-6)


def test_read_request_gets_esc_reply():
    events = []
    emu = _emulator(events)
    emu.feed(b"S6\rO\r")
    # read_speed(RB_DRIVE): READ, single, drive, SPEED, node 3
    req = team_build_custom_can_id(1, 1, 0, 0, 3)
    out = emu.feed(python_can_line(req, struct.pack("<f", 0.0)))
    assert out.startswith(b"\r")
    line = out[1:]
    assert line.endswith(b"\r") and line[:1] == b"t"
    rid = int(line[1:4], 16)
    parsed = slcan.CanId.parse(rid)
    assert parsed.sender == 1 and parsed.action == 1 and parsed.node == 3 and parsed.spec == 0
    dlc = int(line[4:5])
    data = bytes.fromhex(line[5:5 + 2 * dlc].decode())
    assert dlc == 4 and struct.unpack("<f", data)[0] == pytest.approx(1234.5)


def test_garbage_lines():
    emu = _emulator([])
    assert emu.feed(b"\r\r") == b""
    assert emu.feed(b"Y\r") == slcan.BEL
    emu.feed(b"S6\rO\r")
    assert emu.feed(b"t02\r") == slcan.BEL        # truncated
    assert emu.feed(b"t0209\r") == slcan.BEL      # dlc > 8
    assert emu.feed(b"t0202AA\r") == slcan.BEL    # data shorter than dlc


# --- through a real pty with python-can's slcan driver ----------------------------------------
@pytest.fixture
def pty_esc():
    events = []
    emu = _emulator(events)
    d = tempfile.mkdtemp()
    link = os.path.join(d, "ttyFAKECAN")
    master, slave, _ = slcan.make_pty(link)
    stop = threading.Event()
    th = threading.Thread(target=slcan.serve_pty, args=(master, emu, stop), daemon=True)
    th.start()
    yield link, emu, events
    stop.set()
    th.join(1.0)
    os.close(master)
    os.close(slave)
    os.remove(link)


def test_python_can_bus_over_pty(pty_esc):
    can = pytest.importorskip("can")
    link, emu, events = pty_esc
    bus = can.interface.Bus(interface="slcan", channel=link, bitrate=500000, sleep_after_open=0)
    try:
        deadline = time.time() + 2.0
        while not emu.is_open and time.time() < deadline:  # the pty thread processes asynchronously
            time.sleep(0.01)
        assert emu.is_open and emu.bitrate == 500000
        can_id, data = team_multi_speed_frame(team_mqtt_broadcast([400, 400, 400, 400]))
        bus.send(can.Message(arbitration_id=can_id, data=list(data), dlc=8, is_extended_id=False))
        # READ voltage from LF_DRIVE and wait for the ESC reply
        req = team_build_custom_can_id(1, 1, 0, 2, 1)
        bus.send(can.Message(arbitration_id=req, data=list(struct.pack("<f", 0.0)), dlc=4,
                             is_extended_id=False))
        rx = bus.recv(timeout=2.0)
        assert rx is not None, "no ESC reply"
        assert (rx.arbitration_id >> 10) & 1 == 1
        assert struct.unpack("<f", bytes(rx.data[:4]))[0] == pytest.approx(24.0)
        deadline = time.time() + 1.0
        while not any(e.kind == "speed" for e in events) and time.time() < deadline:
            time.sleep(0.01)
        speed = [e for e in events if e.kind == "speed"][0]
        assert speed.raw == (400.0, 400.0, -400.0, -400.0)
    finally:
        bus.shutdown()


@pytest.mark.skipif(not os.environ.get("TEAM_DRIVE_SCRIPTS"),
                    reason="set TEAM_DRIVE_SCRIPTS=/path/to/rover-2025/drive/scripts")
def test_team_drive_interface_over_pty(pty_esc, monkeypatch):
    pytest.importorskip("can")
    link, emu, events = pty_esc
    scripts = os.environ["TEAM_DRIVE_SCRIPTS"]
    monkeypatch.syspath_prepend(scripts)
    import importlib

    import can
    dcan = importlib.import_module("driveCANCommunication")
    # the team code uses the default 2 s sleep after open; keep it (it is what the rover does)
    station = dcan.CANStation(interface="slcan", channel=link, bitrate=500000)
    try:
        assert isinstance(station.bus, can.BusABC)
        drive = dcan.DriveInterface(dcan.ESCInterface(station))
        drive.broadcast_multi_motor_speeds([1000, -1000, -1000, 1000])
        drive.read_voltage(dcan.NodeID.RF_DRIVE)
        info = station.recv_msg(timeout=2.0)
        assert info is not None and info[0] == 0 and info[2] == pytest.approx(24.0)
        status = drive.getAllMotorStatus()  # FAULTS read -> our reply_value gives 24.0 != 0
        assert len(status) == 4
        deadline = time.time() + 1.0
        while not any(e.kind == "speed" for e in events) and time.time() < deadline:
            time.sleep(0.01)
        assert [e for e in events if e.kind == "speed"][0].raw == (1000.0, -1000.0, -1000.0, 1000.0)
    finally:
        station.close()
        sys.modules.pop("driveCANCommunication", None)
