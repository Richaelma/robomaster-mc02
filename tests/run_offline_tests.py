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
    "-Imodules/message_center", "-Imodules/safety", "-Ibsp/can", "tests/test_chassis_drive.c",
    "application/chassis/chassis.c", "application/chassis/omni_kinematics.c",
    "modules/motor/DJImotor/dji_motor.c", "modules/motor/motor_manager.c", "modules/safety/safety.c", "bsp/can/bsp_can.c", "modules/algorithm/controller.c", "-lm",
)

INS_FLAGS = (
    "-DARM_MATH_MATRIX_CHECK", "-Itests/ins_stubs", "-Imodules/algorithm",
    "modules/algorithm/QuaternionEKF.c", "modules/algorithm/kalman_filter.c",
    "modules/algorithm/control_math.c",
    *(f"Drivers/CMSIS/DSP/Source/MatrixFunctions/arm_mat_{name}_f32.c"
      for name in ("init", "add", "sub", "mult", "trans", "inverse")), "-lm",
)

ACTUATOR_APPS = (
    "-include", "tests/fixtures/actuator_profile.h", "-Imodules/imu",
    "-Itests/chassis_drive_stubs", "-Iapplication", "-Iapplication/gimbal", "-Iapplication/shoot",
    "-Ibsp/can", "-Imodules", "-Imodules/motor", "-Imodules/motor/DJImotor",
    "-Imodules/motor/DMmotor", "-Imodules/motor/LKmotor", "-Imodules/algorithm",
    "-Imodules/daemon", "-Imodules/safety", "tests/test_actuator_apps.c",
    "application/gimbal/gimbal.c", "application/shoot/shoot.c", "modules/motor/DMmotor/dmmotor.c",
    "modules/motor/DMmotor/dm_feedback.c", "modules/motor/DJImotor/dji_motor.c",
    "modules/motor/LKmotor/mg_motor.c", "modules/motor/LKmotor/lk_feedback.c",
    "modules/algorithm/controller.c", "modules/algorithm/control_math.c",
    "modules/motor/motor_manager.c", "modules/safety/safety.c", "-lm",
)

CASES = (
    ("actuator_apps_default", ACTUATOR_APPS),
    ("actuator_apps_unconfigured", ("-DMC02_CAN2_BITRATE_CONFIRMED=1", "-DMC02_CAN3_BITRATE_CONFIRMED=1",
        "-DMC02_FRICTION_PROFILE_CONFIRMED=1", "-DMC02_MG_PROFILE_CONFIRMED=1",
        "-DMC02_MG_PROTOCOL_CONFIRMED=1", "-DMC02_GIMBAL_PROFILE_CONFIRMED=1",
        "-DMC02_J4310_PROTOCOL_CONFIRMED=1", *ACTUATOR_APPS)),
    ("actuator_apps_synthetic", ("-DACTUATOR_TEST_CONFIGURED=1", *ACTUATOR_APPS)),
    ("p630_speed", ("-Itests/chassis_drive_stubs", "-Ibsp/can", "-Imodules/motor",
        "-Imodules/motor/DJImotor", "-Imodules/algorithm", "-Imodules/daemon",
        "-Imodules/safety", "-Imodules", "tests/test_p630_speed.c",
        "modules/motor/DJImotor/dji_motor.c", "modules/motor/motor_manager.c",
        "modules/safety/safety.c", "modules/algorithm/controller.c", "-lm")),
    ("j4310_control", ("-include", "tests/fixtures/dm_control_profile.h",
        "-Itests/chassis_drive_stubs", "-Ibsp/can", "-Imodules/motor",
        "-Imodules/motor/DMmotor", "-Imodules/safety", "tests/test_dm_control.c",
        "modules/motor/DMmotor/dmmotor.c", "modules/motor/DMmotor/dm_feedback.c",
        "modules/motor/motor_manager.c", "modules/safety/safety.c", "bsp/can/bsp_can.c", "-lm")),
    ("mg_control", ("-Itests/chassis_drive_stubs", "-Ibsp/can", "-Imodules/motor/LKmotor",
        "-Imodules/motor", "tests/test_mg_control.c", "modules/motor/LKmotor/mg_motor.c",
        "modules/motor/LKmotor/lk_feedback.c", "-lm")),
    ("motor_feedback_runtime", ("-include", "tests/fixtures/passive_motors_profile.h",
        "-Itests/chassis_drive_stubs", "-Iapplication", "-Ibsp/can", "-Imodules/motor",
        "-Imodules/motor/DJImotor", "-Imodules/motor/LKmotor", "-Imodules/motor/DMmotor",
        "-Imodules/daemon", "-Imodules/algorithm", "-Imodules/safety", "tests/test_motor_feedback_runtime.c",
        "modules/motor/motor_task.c", "modules/motor/motor_manager.c", "modules/safety/safety.c",
        "modules/motor/DMmotor/dm_feedback.c", "modules/motor/LKmotor/lk_feedback.c",
        "modules/motor/LKmotor/mg_motor.c", "-lm")),
    ("bsp_pwm", ("-Itests/pwm_stubs", "-Ibsp/pwm", "tests/test_bsp_pwm.c", "bsp/pwm/bsp_pwm.c", "-lm")),
    ("system_services", ("-Itests/vtm_operator_stubs", "-Imodules/message_center", "-Imodules/daemon",
        "tests/test_system_services.c", "modules/message_center/message_center.c", "modules/daemon/daemon.c")),
    ("lk_mg_synthetic", ("-include", "tests/fixtures/mg_feedback_profile.h", "-Itests/chassis_drive_stubs",
        "-Ibsp/can", "-Imodules/motor/LKmotor", "-Imodules/motor", "tests/test_lk_feedback.c",
        "modules/motor/LKmotor/lk_feedback.c", "modules/motor/motor_manager.c", "-lm")),
    ("services", ("-Imodules/motor", "-Imodules/safety", "-Imodules/diagnostics",
        "tests/test_services.c", "modules/motor/motor_manager.c", "modules/safety/safety.c",
        "modules/diagnostics/diagnostics.c")),
    ("bsp_can", ("-Itests/chassis_drive_stubs", "-Ibsp/can", "tests/test_bsp_can.c", "bsp/can/bsp_can.c")),
    ("algorithm_math", ("-Itests/chassis_drive_stubs", "-Imodules/algorithm",
        "tests/test_algorithm_math.c", "modules/algorithm/controller.c", "modules/algorithm/control_math.c", "-lm")),
    ("ins_ekf", ("tests/test_ins_ekf.c", *INS_FLAGS)),
    ("ins_sensor", ("-Imodules/imu", "tests/test_ins_sensor.c", "modules/imu/ins_task.c",
        "modules/imu/BMI088driver.c", "modules/imu/BMI088Middleware.c", "modules/algorithm/controller.c", *INS_FLAGS)),
    ("protocol_data", ("-Itests/vtm_operator_stubs", "-Imodules/referee", "-Imodules/master_machine",
        "-Imodules/algorithm", "tests/test_protocol_data.c", "modules/referee/referee_data.c",
        "modules/master_machine/diagnostic_protocol.c", "modules/algorithm/crc16.c", "-lm")),
    ("protocol_referee", ("-Itests/dbus_operator_stubs", "-Itests/vtm_operator_stubs", "-Iapplication",
        "-Ibsp/usart", "-Imodules/referee", "tests/test_protocol_referee.c", "modules/referee/rm_referee.c",
        "modules/referee/referee_data.c", "modules/referee/referee_stream.c", "modules/referee/crc_ref.c", "-lm")),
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
        f"{SEASKY}/seasky_protocol.c", f"{SEASKY}/diagnostic_protocol.c", "modules/algorithm/crc8.c", "modules/algorithm/crc16.c",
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
        "-Imodules/motor", "tests/test_lk_feedback.c", "modules/motor/LKmotor/lk_feedback.c",
        "modules/motor/motor_manager.c", "-lm",
    )),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default="gcc", help="Native C compiler")
    parser.add_argument("--cxx", default="g++", help="Native C++ compiler")
    parser.add_argument("--spvision-root", type=Path, help="Optional local sp_vision_25 source directory")
    options = parser.parse_args()
    extension = ".exe" if os.name == "nt" else ""
    passed = 0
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
            passed += 1
            if label == "protocol_data":
                subprocess.run([sys.executable, "tests/test_protocol_virtual_mc02.py", str(executable)],
                               cwd=ROOT, check=True)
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
            passed += 1

    print(f"Passed {passed} native executable configurations and protocol tool checks", flush=True)


if __name__ == "__main__":
    main()
