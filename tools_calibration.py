#!/usr/bin/env python3
"""Fit, install, back up and restore per-unit PSU calibration."""

import argparse
import json
import re
import time
from datetime import datetime

import serial

CHANNELS = ("VSET", "ISET", "VREAD", "IREAD")
SHORT_COMMAND = {
    "VSET": "CVS",
    "ISET": "CIS",
    "VREAD": "CVR",
    "IREAD": "CIR",
}
COEFFICIENT_RE = re.compile(
    r"^CAL (VSET|ISET|VREAD|IREAD) gain=(-?\d+) offset=(-?\d+)$"
)


class Board:
    def __init__(self, port):
        self.serial = serial.Serial(port, 9600, timeout=0.1)
        self.serial.reset_input_buffer()

    def close(self):
        self.serial.close()

    def command(self, command, quiet=0.35, timeout=3.0):
        self.serial.reset_input_buffer()
        self.serial.write((command + "\n").encode("ascii"))
        self.serial.flush()
        lines = []
        deadline = time.monotonic() + timeout
        last_data = time.monotonic()
        while time.monotonic() < deadline:
            raw = self.serial.readline()
            if raw:
                last_data = time.monotonic()
                text = raw.decode("ascii", "replace").strip()
                if text:
                    lines.append(text)
            elif lines and time.monotonic() - last_data >= quiet:
                break
        return lines

    def command_until(self, command, prefix, attempts=20, **kwargs):
        """Retry commands crossing the deliberately slow isolated UART."""
        last = []
        for _ in range(attempts):
            last = self.command(command, **kwargs)
            if any(line.startswith(prefix) for line in last):
                return last
            time.sleep(0.1)
        raise RuntimeError(f"{command!r} failed after {attempts} attempts: {last!r}")

    def calibration(self):
        last = []
        for _ in range(20):
            lines = self.command("CAL?")
            last = lines
            coefficients = {}
            metadata = {}
            for line in lines:
                match = COEFFICIENT_RE.match(line)
                if match:
                    coefficients[match.group(1)] = {
                        "gain": int(match.group(2)),
                        "offset": int(match.group(3)),
                    }
                elif line.startswith("CAL source="):
                    for item in line[4:].split():
                        key, value = item.split("=", 1)
                        metadata[key] = value
            if set(coefficients) == set(CHANNELS) and metadata:
                return {"metadata": metadata, "channels": coefficients}
            time.sleep(0.1)
        raise RuntimeError(f"incomplete CAL? response: {last!r}")

    def install(self, coefficients, save):
        self.command_until("ZERO", "OK ZERO")
        for channel, values in coefficients.items():
            for attempt in range(20):
                self.command_until(
                    f"{SHORT_COMMAND[channel]} "
                    f"{values['gain']} {values['offset']}",
                    "OK CAL SET",
                )
                # A corrupted line can remain syntactically valid. Never save
                # it until firmware echoes the exact requested coefficients.
                actual = self.calibration()["channels"][channel]
                if actual == values:
                    break
                time.sleep(0.1)
            else:
                raise RuntimeError(
                    f"{channel} verification failed after {attempt + 1} "
                    f"attempts: wanted {values!r}, read back {actual!r}"
                )
        if save:
            self.command_until(
                "CAL SAVE", "OK CAL SAVED", timeout=5.0, attempts=20
            )
            stored = self.calibration()
            persisted = all(
                stored["channels"].get(channel) == values
                for channel, values in coefficients.items()
            )
            if (stored["metadata"].get("source") != "flash" or
                    not persisted):
                raise RuntimeError(f"Flash verification failed: {stored!r}")


def fit(points):
    if len(points) < 2:
        raise ValueError("at least two calibration points are required")
    count = len(points)
    sx = sum(x for x, _ in points)
    sy = sum(y for _, y in points)
    sxx = sum(x * x for x, _ in points)
    sxy = sum(x * y for x, y in points)
    denominator = count * sxx - sx * sx
    if denominator == 0:
        raise ValueError("calibration point x values must not all be equal")
    slope = (count * sxy - sx * sy) / denominator
    intercept = (sy - slope * sx) / count
    if slope <= 0:
        raise ValueError("fitted gain must be positive")
    return {
        "gain": round(slope * 1_000_000),
        "offset": round(intercept * 1_000_000),
        "slope": slope,
        "intercept": intercept,
    }


def parse_point(text):
    try:
        x, y = text.split(":", 1)
        point = (float(x), float(y))
    except ValueError as error:
        raise argparse.ArgumentTypeError("point must be X:Y") from error
    if not 0 <= point[0] <= 4095:
        raise argparse.ArgumentTypeError("X must be an ADC/DAC code from 0 to 4095")
    return point


def main():
    parser = argparse.ArgumentParser(
        description="Manage the two-page nonvolatile PSU calibration"
    )
    parser.add_argument("--port", help="isolated board UART device")
    subparsers = parser.add_subparsers(dest="action", required=True)

    subparsers.add_parser("show")

    backup = subparsers.add_parser("backup")
    backup.add_argument("file")

    restore = subparsers.add_parser("restore")
    restore.add_argument("file")
    restore.add_argument("--save", action="store_true")

    fit_parser = subparsers.add_parser("fit")
    fit_parser.add_argument("channel", choices=CHANNELS)
    fit_parser.add_argument(
        "--point", action="append", type=parse_point, required=True,
        help="X:Y, where X is DAC/ADC code and Y is measured mV/mA"
    )
    fit_parser.add_argument("--apply", action="store_true")
    fit_parser.add_argument("--save", action="store_true")

    defaults = subparsers.add_parser("defaults")
    defaults.add_argument("--save", action="store_true")

    args = parser.parse_args()
    needs_board = (
        args.action in {"show", "backup", "restore", "defaults"} or
        (args.action == "fit" and (args.apply or args.save))
    )
    if needs_board and not args.port:
        parser.error("--port is required for this operation")
    board = Board(args.port) if needs_board else None
    try:
        if args.action == "show":
            print(json.dumps(board.calibration(), indent=2))
        elif args.action == "backup":
            snapshot = board.calibration()
            snapshot["timestamp"] = datetime.now().astimezone().isoformat()
            with open(args.file, "w", encoding="utf-8") as output:
                json.dump(snapshot, output, indent=2)
                output.write("\n")
            print(f"saved {args.file}")
        elif args.action == "restore":
            with open(args.file, encoding="utf-8") as source:
                snapshot = json.load(source)
            board.install(snapshot["channels"], args.save)
            print("restored to " + ("Flash" if args.save else "RAM only"))
        elif args.action == "fit":
            result = fit(args.point)
            coefficients = {
                args.channel: {
                    "gain": result["gain"],
                    "offset": result["offset"],
                }
            }
            print(
                f"{args.channel}: y={result['slope']:.9f}*x"
                f"{result['intercept']:+.9f}; "
                f"gain={result['gain']} offset={result['offset']}"
            )
            print(
                f"command: CAL SET {args.channel} "
                f"{result['gain']} {result['offset']}"
            )
            if args.apply or args.save:
                board.install(coefficients, args.save)
                print("installed to " + ("Flash" if args.save else "RAM only"))
        elif args.action == "defaults":
            response = board.command("ZERO")
            if not any(line.startswith("OK ZERO") for line in response):
                raise RuntimeError(f"ZERO failed: {response!r}")
            response = board.command("CAL DEFAULT")
            if not any(line.startswith("OK CAL DEFAULT") for line in response):
                raise RuntimeError(f"CAL DEFAULT failed: {response!r}")
            if args.save:
                response = board.command("CAL SAVE", timeout=5.0)
                if not any(line.startswith("OK CAL SAVED") for line in response):
                    raise RuntimeError(f"CAL SAVE failed: {response!r}")
            print("defaults loaded to " + ("Flash" if args.save else "RAM only"))
    finally:
        if board is not None:
            board.close()


if __name__ == "__main__":
    main()
