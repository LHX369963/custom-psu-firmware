#!/usr/bin/env python3
"""Update the relocated PSU application through its isolated CH340 UART."""

import argparse
import binascii
import struct
import sys
import time

import serial

SOF = b"\xA5\x5A"
APP_BASE = 0x08002000
APP_CAPACITY = 0xD800
COMMANDS = {"ping": 0x01, "erase": 0x02, "write": 0x03,
            "verify": 0x04, "boot": 0x05, "info": 0x06}
STATUS = {0: "OK", 1: "bad command", 2: "bad length", 3: "bad range",
          4: "flash error", 5: "verify error", 6: "no application"}


class ProtocolError(RuntimeError):
    pass


class Bootloader:
    def __init__(self, port: str):
        self.serial = serial.Serial(port, 9600, timeout=0.2)
        self.sequence = 0

    def close(self):
        self.serial.close()

    def enter(self):
        self.serial.reset_input_buffer()
        # The 9600-baud application historically polled RX with a marginal
        # one-millisecond timeout.  Pace the entry command so every byte is
        # accepted even while automatic telemetry is being transmitted.
        # Retry entry because PC817 rise/fall margin can occasionally corrupt
        # one command byte.  A reset/disconnect after the acknowledgement is
        # expected; reopen the CH340 before speaking the binary protocol.
        entered = False
        for _ in range(5):
            for byte in b"FWUPDATE\n":
                self.serial.write(bytes((byte,)))
                self.serial.flush()
                time.sleep(0.005)
            deadline = time.monotonic() + 0.6
            response = b""
            try:
                while time.monotonic() < deadline:
                    response += self.serial.read(256)
                    if b"entering bootloader" in response:
                        entered = True
                        break
            except serial.SerialException:
                entered = True
            if entered:
                break
        if not entered:
            raise ProtocolError("application did not acknowledge FWUPDATE")
        self.serial.close()
        time.sleep(0.35)
        self.serial.open()
        self.serial.reset_input_buffer()
        self.transact("ping", retries=10)

    def _frame(self, command: int, sequence: int, payload: bytes) -> bytes:
        header = struct.pack("<BBH", command, sequence, len(payload))
        crc = binascii.crc32(header + payload) & 0xFFFFFFFF
        return SOF + header + payload + struct.pack("<I", crc)

    def _receive(self, expected_command: int, expected_sequence: int):
        deadline = time.monotonic() + 2.5
        matched = 0
        while time.monotonic() < deadline:
            byte = self.serial.read(1)
            if not byte:
                continue
            if byte[0] == SOF[matched]:
                matched += 1
                if matched == 2:
                    break
            else:
                matched = 1 if byte == SOF[:1] else 0
        else:
            raise ProtocolError("response timeout")
        header = self.serial.read(4)
        if len(header) != 4:
            raise ProtocolError("short response header")
        command, sequence, length = struct.unpack("<BBH", header)
        payload = self.serial.read(length)
        raw_crc = self.serial.read(4)
        if len(payload) != length or len(raw_crc) != 4:
            raise ProtocolError("short response")
        actual_crc = binascii.crc32(header + payload) & 0xFFFFFFFF
        if actual_crc != struct.unpack("<I", raw_crc)[0]:
            raise ProtocolError("response CRC mismatch")
        if command != (expected_command | 0x80) or sequence != expected_sequence:
            raise ProtocolError("unexpected response")
        if not payload:
            raise ProtocolError("missing status")
        if payload[0] != 0:
            raise ProtocolError(STATUS.get(payload[0], f"status {payload[0]}"))
        return payload[1:]

    def transact(self, name: str, payload: bytes = b"", retries: int = 3):
        command = COMMANDS[name]
        sequence = self.sequence
        frame = self._frame(command, sequence, payload)
        last_error = None
        for _ in range(retries):
            self.serial.write(frame)
            self.serial.flush()
            try:
                result = self._receive(command, sequence)
                self.sequence = (self.sequence + 1) & 0xFF
                return result
            except ProtocolError as error:
                last_error = error
                self.serial.reset_input_buffer()
        raise ProtocolError(f"{name}: {last_error}")


def validate_image(image: bytes):
    if len(image) < 8 or len(image) > APP_CAPACITY:
        raise ProtocolError(f"image size must be 8..{APP_CAPACITY} bytes")
    stack, reset = struct.unpack_from("<II", image)
    if not 0x20000000 <= stack < 0x20005000 or stack & 3:
        raise ProtocolError(f"invalid initial stack pointer 0x{stack:08X}")
    if not APP_BASE <= (reset & ~1) < APP_BASE + APP_CAPACITY or not reset & 1:
        raise ProtocolError(
            f"reset vector 0x{reset:08X} is not linked for 0x{APP_BASE:08X}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", required=True, help="CH340 serial device")
    parser.add_argument("--no-enter", action="store_true",
                        help="board is already waiting in the bootloader")
    parser.add_argument("image", help="relocated application .bin")
    args = parser.parse_args()

    image = open(args.image, "rb").read()
    validate_image(image)
    crc = binascii.crc32(image) & 0xFFFFFFFF
    board = Bootloader(args.port)
    try:
        if args.no_enter:
            board.transact("ping", retries=10)
        else:
            board.enter()
        info = board.transact("info")
        version, base, capacity, calibration = struct.unpack("<BIII", info)
        if base != APP_BASE or len(image) > capacity:
            raise ProtocolError("bootloader memory map does not match image")
        print(f"bootloader v{version}, app=0x{base:08X}, calibration=0x{calibration:08X}")
        print(f"erasing {len(image)} bytes; CRC32={crc:08X}")
        board.transact("erase", struct.pack("<II", len(image), crc), retries=1)
        for offset in range(0, len(image), 256):
            chunk = image[offset:offset + 256]
            board.transact("write", struct.pack("<I", offset) + chunk)
            print(f"\rwriting {offset + len(chunk):5d}/{len(image)}", end="", flush=True)
        print("\nverifying")
        actual, = struct.unpack("<I", board.transact(
            "verify", struct.pack("<II", len(image), crc)))
        if actual != crc:
            raise ProtocolError(f"device CRC {actual:08X} != {crc:08X}")
        board.transact("boot")
        print("update complete; calibration pages were preserved")
    finally:
        board.close()


if __name__ == "__main__":
    try:
        main()
    except (OSError, serial.SerialException, ProtocolError) as error:
        print(f"error: {error}", file=sys.stderr)
        sys.exit(1)
