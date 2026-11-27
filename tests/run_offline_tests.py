"""Compile and run the MC02 host tests without connecting to hardware."""

import argparse
import os
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
REMOTE = "modules/remote"
REFEREE = "modules/referee"
SEASKY = "modules/master_machine"
VTM_PLATFORM = "tests/vtm_operator_stubs"

CASES = (
    ("omni_chassis", ("-Iapplication/chassis", "-Imodules", "tests/chassis_omni_test.c", "-lm")),
    ("operator_state", ("-Iapplication/cmd", "tests/test_operator_state.c", "-lm")),
    ("dbus", (
        "-DDISABLE_LOG_SYSTEM=1", "-DMC02_DAEMON_TASK_DELAY_MS=10u",
        "-Itests/dbus_operator_stubs", f"-I{VTM_PLATFORM}", f"-I{REMOTE}",
        "-Imodules/daemon", "-Ibsp/usart", "-Ibsp/log",
        "-IMiddlewares/Third_Party/SEGGER/RTT", "-IMiddlewares/Third_Party/SEGGER/Config",
        "tests/test_dbus_operator.c", f"{REMOTE}/remote_control.c",
    )),
    ("vtm", (
        f"-I{VTM_PLATFORM}", f"-I{REMOTE}", f"-I{REFEREE}", "-Ibsp/usart",
        "tests/test_vtm_operator.c", f"{REMOTE}/vtm_operator.c", f"{REFEREE}/crc_ref.c",
    )),
    ("referee", (
        f"-I{REFEREE}", "tests/test_referee_stream.c",
        f"{REFEREE}/referee_stream.c", f"{REFEREE}/crc_ref.c",
    )),
    ("seasky", (
        f"-I{VTM_PLATFORM}", f"-I{SEASKY}", "-Imodules/algorithm", "tests/test_seasky_attitude.c",
        f"{SEASKY}/seasky_protocol.c", "modules/algorithm/crc8.c", "modules/algorithm/crc16.c",
    )),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default="gcc", help="Native C compiler")
    parser.add_argument("--cxx", default="g++", help="Native C++ compiler")
    parser.add_argument("--spvision-root", type=Path, help="Optional local sp_vision_25 source directory")
    options = parser.parse_args()
    extension = ".exe" if os.name == "nt" else ""
    with tempfile.TemporaryDirectory(prefix="mc02-offline-") as temporary:
        for label, flags in CASES:
            executable = Path(temporary) / (label + extension)
            print(f"Testing {label}", flush=True)
            subprocess.run(
                [options.cc, "-std=c11", "-Wall", "-Wextra", "-Werror", *flags,
                 "-o", str(executable)],
                cwd=ROOT, check=True,
            )
            subprocess.run([str(executable)], cwd=ROOT, check=True)
        if options.spvision_root is not None:
            spvision = options.spvision_root.resolve()
            executable = Path(temporary) / ("spvision_seasky" + extension)
            print("Testing the SPVision SeaSky receiver with an in-memory serial source", flush=True)
            subprocess.run(
                [options.cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror",
                 "-Itests/seasky_host_stubs", f"-I{spvision}",
                 "tests/test_spvision_seasky.cpp", str(spvision / "io/seasky/seasky.cpp"),
                 "-o", str(executable)],
                cwd=ROOT, check=True,
            )
            subprocess.run([str(executable)], cwd=ROOT, check=True)


if __name__ == "__main__":
    main()
