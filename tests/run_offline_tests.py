"""Compile and run the MC02 host tests without connecting to hardware."""

import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
REMOTE = "modules/remote"
REFEREE = "modules/referee"
SEASKY = "modules/master_machine"
VTM_PLATFORM = "tests/vtm_operator_stubs"
CHASSIS_DRIVE = (
    "-Itests/chassis_drive_stubs", "-Iapplication", "-Iapplication/chassis",
    "-Imodules", "-Imodules/algorithm", "-Imodules/motor", "-Imodules/motor/DJImotor", "-Imodules/daemon",
    "-Imodules/message_center", "-Ibsp/can", "tests/test_chassis_drive.c",
    "application/chassis/chassis.c", "application/chassis/omni_kinematics.c",
    "modules/motor/DJImotor/dji_motor.c", "bsp/can/bsp_can.c", "modules/algorithm/controller.c", "-lm",
)

CASES = (
    ("omni_chassis", (
        "-Iapplication", "-Iapplication/chassis", "-Imodules", "tests/chassis_omni_test.c",
        "application/chassis/omni_kinematics.c", "-lm",
    )),
    ("operator_state", ("-Iapplication/cmd", "tests/test_operator_state.c", "-lm")),
    ("controller", (
        "-Imodules/algorithm", "-Itests/chassis_drive_stubs", "tests/test_controller.c",
        "modules/algorithm/controller.c", "-lm",
    )),
    ("chassis_drive_default", CHASSIS_DRIVE),
    ("chassis_unconfigured", ("-DMC02_CHASSIS_PROFILE_CONFIRMED=1", *CHASSIS_DRIVE)),
    ("chassis_feedback_only", ("-DMC02_CHASSIS_FEEDBACK_ONLY=1", *CHASSIS_DRIVE)),
    ("chassis_drive_synthetic", (
        "-include", "tests/fixtures/omni_profile.h", *CHASSIS_DRIVE,
    )),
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
        "-Iapplication", "-Itests/vision_usb_stubs", f"-I{VTM_PLATFORM}", f"-I{SEASKY}",
        "-Ibsp/usart", "-Itests/chassis_drive_stubs", "-Imodules/algorithm",
        "tests/test_seasky_attitude.c", f"{SEASKY}/master_process.c",
        f"{SEASKY}/seasky_protocol.c", "modules/algorithm/crc8.c", "modules/algorithm/crc16.c",
    )),
    ("rs485_usart", (
        "-DDISABLE_LOG_SYSTEM=1", "-Itests/rs485_usart_stubs", "-Ibsp/usart", "-Ibsp/log",
        "-IMiddlewares/Third_Party/SEGGER/RTT", "-IMiddlewares/Third_Party/SEGGER/Config",
        "tests/test_rs485_usart.c", "bsp/usart/bsp_usart.c",
    )),
    ("j4310_feedback", (
        "-Imodules/motor/DMmotor", "tests/dm_feedback_test.c",
        "modules/motor/DMmotor/dm_feedback.c", "-lm",
    )),
    ("lk_mg_feedback", (
        "-Itests/chassis_drive_stubs", "-Ibsp/can", "-Imodules/motor/LKmotor",
        "tests/test_lk_feedback.c", "modules/motor/LKmotor/lk_feedback.c",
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
            if label == "vtm":
                subprocess.run(
                    [sys.executable, "tests/test_vtm_keyboard.py", str(executable)],
                    cwd=ROOT, check=True,
                )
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
