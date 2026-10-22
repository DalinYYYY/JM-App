"""Run production speed-limit paths with peripheral stubs, without hardware."""
from pathlib import Path
import os
import shutil
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[3]
compiler = os.environ.get("CLANG") or shutil.which("clang")
if not compiler:
    raise SystemExit("clang is required")
sys.stdout.reconfigure(encoding="utf-8")
with tempfile.TemporaryDirectory(prefix="jointmotor-speed-limit-") as directory:
    temp = Path(directory)
    (temp / "arm_math.h").write_text(
        "#pragma once\n#include <math.h>\n#define arm_sin_f32 sinf\n#define arm_cos_f32 cosf\n",
        encoding="utf-8")
    # Compile the actual ISR coordinate-conversion block verbatim; hardware-heavy
    # scheduling is checked separately by the adjacent ISR and board builds.
    loop = (root / "User/MotorControl/CascadeControl/motor_loop.c").read_text(encoding="utf-8-sig")
    start = loop.index("\tmotor_ref = m->sys.motor.ref;")
    end = loop.index("\n\t// step3:", start)
    (temp / "speed_limit_conversion.inc").write_text(
        "static motor_ref_t convert_reference(host_loop_t *m) {\n"
        "motor_ref_t motor_ref;\n" + loop[start:end] + "\nreturn motor_ref;\n}\n",
        encoding="utf-8")
    exe = temp / "test_speed_limit.exe"
    args = [compiler, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-DJM_BOARD_V1",
            "-DJM_ENABLE_BODE_SWEEP=1", "-Wno-tautological-constant-out-of-range-compare",
            "-I" + str(temp), "-include",
            str(root / "User/MotorControl/tests/speed_limit_host_stubs.h")]
    args += ["-I" + str(root / p) for p in (
        "User/MotorControl/ControlProcess", "User/MotorControl/CascadeControl",
        "User/MotorControl/PidManager", "User/AppServices/StateMachine",
        "User/AppServices/FaultManager", "User/MotorAlgorithms", "User/DataHub",
        "User/Common", "User/Config", "User/Devices", "User/Driver",
        "User/MotorCalibration", "User/Protocol/joint_proto")]
    common_args = list(args)
    args += [str(root / p) for p in (
        "User/MotorControl/tests/test_speed_limit.c",
        "User/MotorControl/ControlProcess/motor_control.c",
        "User/MotorControl/ControlProcess/ctrl_transition.c",
        "User/MotorControl/ControlProcess/ctrl_transition_mgr.c",
        "User/MotorControl/ControlProcess/ctrl_transition_profile.c",
        "User/MotorControl/CascadeControl/cascade_control.c",
        "User/MotorControl/CascadeControl/current_loop.c",
        "User/MotorControl/PidManager/motor_pid_profile.c",
        "User/MotorAlgorithms/foc_core.c", "User/MotorAlgorithms/foc_decoupling.c",
        "User/MotorAlgorithms/motion_param.c",
        "User/Common/pid_core.c")]
    args += [str(p) for p in (root / "User/MotorControl/Modes").glob("*.c")]
    build = subprocess.run(args + ["-o", str(exe)], capture_output=True, text=True,
                           encoding="utf-8", errors="replace")
    if build.returncode:
        print(build.stdout + build.stderr)
        raise SystemExit(build.returncode)
    result = subprocess.run([str(exe)], capture_output=True, text=True,
                            encoding="utf-8", errors="replace")
    print(result.stdout + result.stderr, end="")
    if result.returncode:
        raise SystemExit(result.returncode)
    # Full electrical startup uses the user's 20261022 R/L/Kt and the existing
    # production bandwidth estimator; it also retains a poor-gain fault case.
    startup = temp / "test_torque_startup.exe"
    startup_args = common_args + [str(root / p) for p in (
        "User/MotorControl/tests/test_torque_startup.c",
        "User/MotorControl/CascadeControl/current_loop.c",
        "User/MotorControl/CascadeControl/cascade_control.c",
        "User/MotorControl/PidManager/motor_pid_profile.c",
        "User/MotorControl/PidManager/motor_pid_autotune.c",
        "User/MotorAlgorithms/foc_core.c", "User/MotorAlgorithms/foc_decoupling.c",
        "User/MotorAlgorithms/motion_param.c", "User/Common/pid_core.c")]
    build = subprocess.run(startup_args + ["-o", str(startup)], capture_output=True,
                           text=True, encoding="utf-8", errors="replace")
    if build.returncode:
        print(build.stdout + build.stderr)
        raise SystemExit(build.returncode)
    result = subprocess.run([str(startup)], capture_output=True, text=True,
                            encoding="utf-8", errors="replace")
    print(result.stdout + result.stderr, end="")
    raise SystemExit(result.returncode)
