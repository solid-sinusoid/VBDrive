#!/usr/bin/env python3
"""Talk to VBDriveEepromService, not the normal motor application or VBBoot."""
import argparse
import hashlib
import os
from pathlib import Path
import socket
import struct
import sys
import time


TX, RX = 0x98FF5101, 0x98FF5102  # Extended CAN IDs including EFF flag
FRAME = struct.Struct("=IBB2x64s")
HEADER = struct.Struct("<2sBBI12sHBBQ")
SIZE = 0x2240
STATUS, READ, PREPARE, CONFIRM, RESET = range(1, 6)
OK, READ_ONLY, READY, ALREADY_VALID, REPAIRED = range(5)
STATES = {OK: "OK", READ_ONLY: "READ_ONLY", READY: "READY", ALREADY_VALID: "ALREADY_VALID",
          REPAIRED: "REPAIRED", 128: "BAD_REQUEST", 129: "RANGE_ERROR", 130: "I2C_ERROR",
          131: "REFERENCE_MISMATCH", 132: "NOT_ARMED", 133: "VERIFY_FAILED", 134: "WRITE_DISABLED"}


def backup(read, path):
    data = read()
    if len(data) != SIZE or data != read():
        raise ValueError("EEPROM reads incomplete or inconsistent")
    with path.open("xb") as out:
        out.write(data)
        out.flush()
        os.fsync(out.fileno())
    if path.read_bytes() != data:
        raise ValueError("backup verification failed")
    print(f"{path}: {len(data)} bytes sha256={hashlib.sha256(data).hexdigest()}", flush=True)
    return data


def check_damage(actual, expected):
    if (len(expected) != SIZE or expected[:4] != b"\x67\x45\x23\x01"
            or actual != b"\xa0" + expected[1:]):
        raise ValueError("expected only byte 0 to differ (A0 instead of 67); no repair requested")


class Service:
    def __init__(self, bus, uid):
        if len(uid) != 12 or uid in (bytes(12), b"\xff"*12):
            raise ValueError("expected a 12-byte STM32 UID")
        self.bus = bus
        self.uid = uid
        self.seq = time.monotonic_ns() & 0xffffffff

    def request(self, op, offset=0, length=0, token=0):
        self.seq = (self.seq + 1) & 0xffffffff
        req = HEADER.pack(b"ES", 1, op, self.seq, self.uid, offset, length, 0, token)
        self.bus.settimeout(5 if op in (PREPARE, CONFIRM) else .5)
        if self.bus.send(FRAME.pack(TX, len(req), 5, req)) != FRAME.size:
            raise OSError("short CAN send")
        raw = self.bus.recv(FRAME.size)
        if len(raw) != FRAME.size:
            raise ValueError("not a CAN FD reply")
        ident, size, flags, reply = FRAME.unpack(raw)
        if ident != RX or size != 64 or not flags & 1 or reply[:20] != req[:20]:
            raise ValueError("wrong CAN reply, UID or sequence")
        status = reply[23]
        if status not in STATES or (op != STATUS and status >= 128):
            raise ValueError(f"service refused: {STATES.get(status, status)}")
        if reply[20:23] != req[20:23] or any(reply[32+length:]):
            raise ValueError("invalid reply range or padding")
        if op in (RESET, READ) and status != OK:
            raise ValueError(STATES[status])
        return status, HEADER.unpack_from(reply)[-1], reply[32:32+length]

    def dump(self):
        return b"".join(self.request(READ, offset, 32)[2] for offset in range(0, SIZE, 32))

    def repair(self, expected, path, prompt):
        check_damage(backup(self.dump, path), expected)
        status, token, _ = self.request(PREPARE)
        if status != READY or not token:
            raise ValueError(f"repair not armed: {STATES[status]}")
        if prompt(f"{self.uid.hex()} byte 0 A0 -> 67. Type REPAIR within 10 s: ") != "REPAIR":
            raise ValueError("cancelled")
        # A missing reply does not mean the byte was not written. Never retry CONFIRM.
        status, _, _ = self.request(CONFIRM, token=token)
        if status != REPAIRED or self.dump() != expected:
            raise ValueError("repair not verified")
        print("REPAIRED: all 8768 bytes match reference")


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--channel", default="can0")
    parser.add_argument("--uid", required=True, help="12-byte STM32 UID in wire order, hex")
    commands = parser.add_subparsers(dest="action", required=True)
    commands.add_parser("status")
    commands.add_parser("backup").add_argument("output", type=Path)
    repair = commands.add_parser("repair", help="requires UID-bound repair firmware and exact reference")
    repair.add_argument("reference", type=Path)
    repair.add_argument("backup", type=Path, help="new file for the pre-write dump")
    commands.add_parser("reset", help="restart into the VBBoot cold window; does not flash")
    args = parser.parse_args()
    uid = bytes.fromhex(args.uid)
    with socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        # CAN_ERR_FLAG in the mask selects error frames instead of data replies.
        mask = socket.CAN_EFF_FLAG | socket.CAN_RTR_FLAG | socket.CAN_EFF_MASK
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, struct.pack("=II", RX, mask))
        bus.bind((args.channel,))
        client = Service(bus, uid)
        print(f"UID={uid.hex()}", flush=True)
        if args.action == "backup":
            backup(client.dump, args.output)
        elif args.action == "repair":
            client.repair(args.reference.read_bytes(), args.backup, input)
        else:
            status, _, _ = client.request(RESET if args.action == "reset" else STATUS)
            print(STATES[status])
            return int(status >= 128)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, EOFError, ValueError) as exc:
        sys.exit(f"Service operation not verified: {exc}. Check status and backup before retrying.")
