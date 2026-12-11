"""Cross-check the PC simulator against the firmware's fixed wire fixtures."""

import importlib.util
import math
from pathlib import Path
import subprocess
import struct
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.dont_write_bytecode = True
SPEC = importlib.util.spec_from_file_location("virtual_mc02", ROOT / "tools/virtual_mc02.py")
CODEC = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(CODEC)


def main():
    expected = bytes.fromhex("a50e00ae0200011e000048410000e8c0000040403785")
    assert CODEC.attitude_frame(12.5, -7.25, 3.0) == expected
    diagnostic = CODEC.diagnostic_frame(timestamp_ms=0x12345678, sequence=42, validity=0x15,
                                       faults=3, can_errors=4, uart_errors=5, imu_errors=6, usb_dropped=7)
    if len(sys.argv) == 2:
        firmware_hex = subprocess.check_output([sys.argv[1]], text=True).splitlines()[0]
        assert diagnostic == bytes.fromhex(firmware_hex)
    parser = CODEC.FrameParser()
    corrupt = bytearray(expected)
    corrupt[10] ^= 1
    result = []
    stream = b"noise" + expected + corrupt + diagnostic + expected
    for byte in stream:
        result.extend(parser.feed(bytes((byte,))))
    assert result == [expected, diagnostic, expected]
    assert parser.invalid_frames > 0 and not parser.buffer
    assert CODEC.describe(diagnostic)["timestamp_ms"] == 0x12345678
    assert CODEC.describe(expected)["pitch_deg"] == -7.25
    invalid = bytearray(expected)
    invalid[8:12] = struct.pack("<f", math.nan)
    invalid[-2:] = struct.pack("<H", CODEC.crc16(invalid[:-2]))
    assert parser.feed(invalid + expected) == [expected]
    with tempfile.TemporaryDirectory(prefix="mc02-virtual-") as directory:
        recording = Path(directory) / "recording.bin"
        replay = Path(directory) / "replay.bin"
        subprocess.run([sys.executable, str(ROOT / "tools/virtual_mc02.py"), "simulate",
                        "--frames", "205", "--output", str(recording)], check=True)
        subprocess.run([sys.executable, str(ROOT / "tools/virtual_mc02.py"), "replay",
                        str(recording), "--output", str(replay)], check=True)
        assert recording.read_bytes() == replay.read_bytes()
        frames = CODEC.FrameParser().feed(recording.read_bytes())
        assert len(frames) == 205 and sum(frame.startswith(b"MC02") for frame in frames) == 2
    print("Virtual MC02 fixtures, fragmented streams and recording replay passed")


if __name__ == "__main__":
    main()
