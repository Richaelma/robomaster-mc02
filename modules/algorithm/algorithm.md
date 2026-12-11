# Algorithms

Current interfaces and verification scope are described in
[Control algorithms and INS](../../.Doc/CONTROL_ALGORITHMS.md).
Use `controller.h` for PID, `control_math.h` for standard radian quaternions,
filters, ramps and encoder unwrapping. Existing Kalman and Quaternion EKF remain
in this directory.

Run `python tests/run_offline_tests.py` for host verification. Hardware parameters
are in `config/`, with synthetic profiles isolated under `tests/fixtures/`.
