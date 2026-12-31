"""Check the menu's CAN protocol without opening can0."""
import struct
import sys
from pathlib import Path
from unittest import TestCase
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "test"))
import can_test_encoder as cli


def reply(data):
    bus = Mock()
    bus.recv.side_effect = [
        cli.can.Message(arbitration_id=0xA0, is_extended_id=False, data=data[i:i + 8])
        for i in range(0, len(data), 8)
    ] + [None]
    return bus


def test_gains():
    bus = reply(struct.pack("<4B3f", 6, 1, 0, 0, 3, 1700, 0))
    assert cli.read_pid(bus, "iq") == {"kp": 3, "ki": 1700, "kd": 0}
    request = bus.send.call_args.args[0]
    assert request.arbitration_id == 0x6A0 and request.data == b"\x01"
    assert cli.encode("pid", 3, "iq", "kp") == bytes.fromhex("010100004040")


def test_targets():
    bus = reply(struct.pack("<4B5f", 6, 255, 3, 1, 0.02, 5, 0, 0.02, 0.25))
    _, values = cli.read_targets(bus)
    assert bus.send.call_args.args[0].data == b"\xff"
    assert values == {"torque": "Задано 0.005", "current": "Из момента 0.02"}
    bus = reply(struct.pack("<4B5f", 6, 255, 2, 0, 5, 2, 0, 0.1, 0.25))
    summary, values = cli.read_targets(bus)
    assert "выключен" in summary and values == {"angle": "Задано 5"}


def test_save():
    for loop, payload in [(None, "01"), ("id", "0100"), ("iq", "0101"),
                          ("velocity", "0102"), ("position", "0103")]:
        bus = reply(b"\x05" + bytes(7))
        assert "сохранён" in cli.save_pid(bus, loop)
        bus.send.assert_called_once()
        request = bus.send.call_args.args[0]
        assert request.arbitration_id == 0x5A0 and not request.is_extended_id
        assert request.data == bytes.fromhex(payload)

    check = TestCase()
    for header, error in [("0501", "ШИМ"), ("0502", "записи"), ("0503", "статус"),
                          ("0600", "Неверный"), ("050001", "Неверный")]:
        bus = reply(bytes.fromhex(header).ljust(8, b"\x00"))
        with check.assertRaisesRegex(ValueError, error):
            cli.save_pid(bus, "iq")
    bus = reply(b"")
    with check.assertRaises(TimeoutError):
        cli.save_pid(bus)
    bus.send.assert_called_once()


def test_save_changes():
    def gains(index, kp):
        return struct.pack("<4B3f", 6, index, 0, 0, kp, 2, 0)

    baseline = {loop: dict(zip(cli.gains_for(loop), (1, 2, 0))) for loop in cli.LOOP}
    ok = bytes([5, 0]) + bytes(6)
    busy = bytes([5, 1]) + bytes(6)

    # Two changes in different loops, one successful write before the refusal.
    bus = reply(gains(0, 1) + gains(1, 3) + ok + gains(2, 4) + busy)
    saved, status = cli.save_changes(bus, baseline)
    assert list(saved) == ["iq"] and saved["iq"]["kp"] == 3 and "ШИМ" in status
    frames = [call.args[0] for call in bus.send.call_args_list]
    assert [(f.arbitration_id, f.data.hex()) for f in frames] == [
        (0x6A0, "00"), (0x6A0, "01"), (0x5A0, "0101"), (0x6A0, "02"), (0x5A0, "0102")
    ]

    baseline.update(saved)
    bus = reply(gains(1, 3))
    assert cli.save_changes(bus, baseline, "iq")[0] == {}
    bus.send.assert_called_once()
    assert bus.send.call_args.args[0].arbitration_id == 0x6A0

    bus = reply(gains(2, 4) + ok)
    saved, _ = cli.save_changes(bus, baseline, "velocity")
    assert list(saved) == ["velocity"] and bus.send.call_args.args[0].data == b"\x01\x02"
    bus = reply(gains(3, 5))
    assert cli.save_changes(bus, baseline, "position")[0] == {}  # No acknowledgement.


if __name__ == "__main__":
    test_gains()
    test_targets()
    test_save()
    test_save_changes()
