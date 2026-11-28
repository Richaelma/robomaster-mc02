"""Run VTM keyboard output through the native build of the firmware parser."""

from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory


sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools.vtm_keyboard import KeyboardControl


def keyboard_frames():
    control = KeyboardControl()
    frames = []

    def send():
        frame = control.frame()
        assert len(frame) == 21
        payload = int.from_bytes(frame[:19], byteorder="little")
        assert (payload >> 65) & 0x7FF == 1024  # Centered dial
        assert (payload >> 63) & 0x03 == 0  # Custom buttons
        assert (payload >> 76) & ((1 << 60) - 1) == 0  # Trigger, mouse and reserved bits
        frames.append(frame)
        control.mark_sent()

    control.key_down("n")  # A held N at startup cannot arm.
    send()
    control.key_up("n")
    control.key_down("c")
    send()
    control.key_up("c")
    control.key_down("w")
    control.key_down("n")  # Non-neutral arming is rejected.
    send()
    control.key_up("w")
    control.key_down("n")  # OS auto-repeat is not a new arm command.
    send()
    control.key_up("n")
    control.key_down("n")
    send()

    for key in ("w", "a", "q", "e"):
        control.key_down(key)
    send()
    control.lose_focus()
    control.key_down("n")  # Focus recovery does not resume an earlier run.
    send()
    return b"".join(frames)


if __name__ == "__main__":
    with TemporaryDirectory(prefix="mc02-vtm-keyboard-") as directory:
        fixture = Path(directory, "keyboard_frames.bin")
        fixture.write_bytes(keyboard_frames())
        subprocess.run([sys.argv[1], str(fixture)], check=True)
