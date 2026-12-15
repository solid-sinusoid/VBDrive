#!/usr/bin/env python3
"""Offline tests: no SocketCAN interface or physical drive required."""
import sys
import struct
import tempfile
import unittest
from unittest.mock import patch, MagicMock
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import eeprom_recovery as recovery


class Bus:
    def __init__(self, data):
        self.data = data
        self.ops = []
        self.uid = bytes(range(12))
        self.lose_reply = False

    def settimeout(self, timeout):
        pass

    def send(self, raw):
        ident, size, flags, request = struct.unpack("=IBB2x64s", raw)
        assert (ident, size, flags & 1) == (0x98FF5101, 32, 1)
        magic, version, op, seq, uid, offset, length, status, token = struct.unpack(
            "<2sBBI12sHBBQ", request[:32])
        assert (magic, version, uid, status) == (b"ES", 1, bytes(range(12)), 0)
        self.ops.append(op)
        if op == 4:
            assert token == 112233 and self.ops[-2] == 3
            self.data = b"\x67" + self.data[1:]
        self.reply = struct.pack("<2sBBI12sHBBQ32s", magic, version, op, seq, self.uid,
                                 offset, length, {3: 2, 4: 4}.get(op, 0),
                                 112233 if op == 3 else 0, self.data[offset:offset+length])
        return len(raw)

    def recv(self, size):
        if self.lose_reply and self.ops[-1] == 4:
            raise TimeoutError
        return struct.pack("=IBB2x64s", 0x98FF5102, 64, 5, self.reply)


class RecoveryTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.backup = Path(tmp.name) / "backup.bin"
        self.reference = b"\x67\x45\x23\x01" + bytes(range(256)) * 34 + bytes(60)
        self.damaged = b"\xa0" + self.reference[1:]
        self.bus = Bus(self.damaged)
        self.client = recovery.Service(self.bus, self.bus.uid)

    def test_uid_mismatch_aborts(self):
        self.bus.uid = bytes(12)
        with self.assertRaises(ValueError):
            self.client.dump()
        self.assertEqual(self.bus.ops, [2])

    def test_cli_receives_data_not_error_frames(self):
        sock = MagicMock()
        sock.send = self.bus.send
        sock.recv = self.bus.recv
        with patch.object(recovery.socket, "socket") as create, \
                patch.object(sys, "argv", ["cli", "--uid", self.bus.uid.hex(), "status"]):
            create.return_value.__enter__.return_value = sock
            self.assertEqual(recovery.main(), 0)
        mask = struct.unpack("=II", sock.setsockopt.call_args.args[2])[1]
        self.assertFalse(mask & recovery.socket.CAN_ERR_FLAG)
        self.assertEqual(mask & 0x9fffffff, 0x9fffffff)

    def test_confirm_once_and_verify(self):
        self.client.repair(self.reference, self.backup, lambda _: "REPAIR")
        self.assertEqual(self.backup.read_bytes(), self.damaged)
        self.assertEqual(self.bus.ops, [2]*548 + [3, 4] + [2]*274)
        self.assertEqual(self.bus.data, self.reference)

    def test_lost_confirmation_reply_never_retries(self):
        self.bus.lose_reply = True
        with self.assertRaises(TimeoutError):
            self.client.repair(self.reference, self.backup, lambda _: "REPAIR")
        self.assertEqual(self.bus.ops.count(4), 1)
        self.assertEqual(self.bus.ops[-1], 4)

    def test_declined_confirmation(self):
        with self.assertRaises(ValueError):
            self.client.repair(self.reference, self.backup, lambda _: "no")
        self.assertNotIn(4, self.bus.ops)

    def test_backup_requires_consistent_reads_and_never_replaces_a_file(self):
        samples = iter([self.reference, self.damaged])
        with self.assertRaises(ValueError):
            recovery.backup(lambda: next(samples), self.backup)
        self.assertFalse(self.backup.exists())
        recovery.backup(lambda: self.reference, self.backup)
        with self.assertRaises(FileExistsError):
            recovery.backup(lambda: self.damaged, self.backup)
        self.assertEqual(self.backup.read_bytes(), self.reference)

    def test_only_exact_header_damage_is_repairable(self):
        recovery.check_damage(self.damaged, self.reference)
        for actual, expected in (
            (self.reference, self.reference),
            (self.damaged, self.damaged),
            (self.damaged[:-1], self.reference[:-1]),
            (self.damaged[:-1] + b"\x01", self.reference),
            (b"\xff" + self.reference[1:], self.reference),
        ):
            with self.assertRaises(ValueError):
                recovery.check_damage(actual, expected)


if __name__ == "__main__":
    unittest.main()
