"""Simulate, replay and inspect MC02 SeaSky attitude and v1 diagnostic telemetry."""

import argparse
from contextlib import contextmanager
import json
import math
from pathlib import Path
import socket
import struct
import sys
import time


DIAGNOSTIC_SIZE = 42
DIAGNOSTIC_FIELDS = (
    "timestamp_ms", "sequence", "validity", "faults", "can_errors",
    "uart_errors", "imu_errors", "usb_dropped",
)


def crc8(data):
    value = 0
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = ((value << 1) ^ (0x31 if value & 0x80 else 0)) & 0xFF
    return value


def crc16(data):
    value = 0xFFFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0xA001 if value & 1 else 0)
    return value


def attitude_frame(yaw, pitch, roll):
    if not all(math.isfinite(value) for value in (yaw, pitch, roll)):
        raise ValueError("Attitude must contain finite degree values")
    header = b"\xA5\x0E\x00"
    body = header + bytes((crc8(header),)) + struct.pack("<HHfff", 2, 0x1E01, yaw, pitch, roll)
    return body + struct.pack("<H", crc16(body))


def diagnostic_frame(**values):
    fields = [values.get(name, 0) for name in DIAGNOSTIC_FIELDS]
    body = b"MC02\x01\x01\x20\x00" + struct.pack("<8I", *fields)
    return body + struct.pack("<H", crc16(body))


class FrameParser:
    def __init__(self):
        self.buffer = bytearray()
        self.invalid_frames = 0

    def feed(self, chunk):
        self.buffer.extend(chunk)
        frames = []
        while self.buffer:
            if self.buffer[0] == 0xA5:
                if len(self.buffer) < 4:
                    break
                payload = int.from_bytes(self.buffer[1:3], "little")
                if payload < 2 or payload > 56 or crc8(self.buffer[:3]) != self.buffer[3]:
                    self.invalid_frames += 1
                    del self.buffer[0]
                    continue
                size = payload + 8
            elif self.buffer[0] == ord("M"):
                if len(self.buffer) < 8:
                    break
                if self.buffer[:8] != b"MC02\x01\x01\x20\x00":
                    self.invalid_frames += 1
                    del self.buffer[0]
                    continue
                size = DIAGNOSTIC_SIZE
            else:
                del self.buffer[0]
                continue
            if len(self.buffer) < size:
                break
            frame = bytes(self.buffer[:size])
            if crc16(frame[:-2]) != int.from_bytes(frame[-2:], "little"):
                self.invalid_frames += 1
                del self.buffer[0]
                continue
            if frame[0] == 0xA5 and frame[4:6] == b"\x02\x00":
                if size != 22 or not all(math.isfinite(value) for value in struct.unpack("<3f", frame[8:20])):
                    self.invalid_frames += 1
                    del self.buffer[0]
                    continue
            frames.append(frame)
            del self.buffer[:size]
        return frames


def describe(frame):
    if frame[:4] == b"MC02":
        return {"type": "diagnostics", "version": 1,
                **dict(zip(DIAGNOSTIC_FIELDS, struct.unpack("<8I", frame[8:40])))}
    command, flags = struct.unpack("<HH", frame[4:8])
    result = {"type": "seasky", "command": command, "flags": flags}
    if command == 2 and len(frame) == 22:
        result.update(zip(("yaw_deg", "pitch_deg", "roll_deg"), struct.unpack("<3f", frame[8:20])))
    else:
        result["payload_hex"] = frame[8:-2].hex()
    return result


@contextmanager
def output_sink(options):
    if options.serial:
        try:
            import serial
        except ModuleNotFoundError as error:
            raise SystemExit("Serial output requires pyserial. Install with python -m pip install pyserial") from error
        with serial.Serial(options.serial, options.baud, write_timeout=1.0) as link:
            yield link.write
    elif options.tcp:
        address, port = options.tcp.rsplit(":", 1)
        with socket.socket() as server:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind((address, int(port)))
            server.listen(1)
            print(f"Waiting for telemetry client on {options.tcp}", file=sys.stderr)
            connection, _ = server.accept()
            with connection:
                yield connection.sendall
    elif options.output == "-":
        yield sys.stdout.buffer.write
    else:
        with Path(options.output).open("wb") as stream:
            yield stream.write


def simulate(options):
    with output_sink(options) as write:
        deadline = time.monotonic()
        for sequence in range(options.frames):
            elapsed = sequence * options.period_ms / 1000.0
            if options.diagnostics_every and (sequence + 1) % options.diagnostics_every == 0:
                frame = diagnostic_frame(timestamp_ms=round(elapsed * 1000), sequence=sequence, validity=1)
            else:
                frame = attitude_frame(30.0 * math.sin(elapsed), 5.0 * math.sin(0.7 * elapsed),
                                       3.0 * math.cos(0.5 * elapsed))
            write(frame)
            if options.realtime:
                deadline += options.period_ms / 1000.0
                time.sleep(max(0.0, deadline - time.monotonic()))


def replay(options):
    parser = FrameParser()
    count = 0
    with Path(options.input).open("rb") as source, output_sink(options) as write:
        while chunk := source.read(256):
            for frame in parser.feed(chunk):
                write(frame)
                count += 1
                if options.realtime:
                    time.sleep(options.period_ms / 1000.0)
    print(f"Replayed {count} valid frames, invalid={parser.invalid_frames}, trailing={len(parser.buffer)}",
          file=sys.stderr)


def inspect(options):
    parser = FrameParser()
    with Path(options.input).open("rb") as source:
        while chunk := source.read(256):
            for frame in parser.feed(chunk):
                print(json.dumps(describe(frame), allow_nan=False))
    print(f"invalid={parser.invalid_frames}, trailing={len(parser.buffer)}", file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    for command in ("simulate", "replay"):
        sub = commands.add_parser(command)
        output = sub.add_mutually_exclusive_group()
        output.add_argument("--output", default="-", help="Binary recording, default stdout")
        output.add_argument("--serial", help="COM port or PTY; requires pyserial")
        output.add_argument("--tcp", help="Listen on HOST:PORT for one TCP client")
        sub.add_argument("--baud", type=int, default=115200)
        sub.add_argument("--period-ms", type=float, default=10.0)
        sub.add_argument("--realtime", action="store_true")
        if command == "simulate":
            sub.add_argument("--frames", type=int, default=1000)
            sub.add_argument("--diagnostics-every", type=int, default=100)
        else:
            sub.add_argument("input")
    inspector = commands.add_parser("inspect")
    inspector.add_argument("input")
    options = parser.parse_args()
    if options.command in ("simulate", "replay") and options.period_ms <= 0:
        parser.error("--period-ms must be positive")
    if options.command == "simulate" and (options.frames < 0 or options.diagnostics_every < 0):
        parser.error("--frames and --diagnostics-every must be nonnegative")
    {"simulate": simulate, "replay": replay, "inspect": inspect}[options.command](options)


if __name__ == "__main__":
    main()
