"""Exercise the production current/PID/FOC paths with peripheral stubs only."""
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
common_sources = (
    "User/MotorControl/CascadeControl/current_loop.c",
    "User/MotorAlgorithms/foc_core.c",
    "User/MotorAlgorithms/foc_decoupling.c",
    "User/MotorControl/PidManager/motor_pid_profile.c",
    "User/Common/pid_core.c",
)
targets = {
    "current_anti_windup": ("User/MotorControl/tests/test_current_anti_windup.c",),
    "torque_startup": (
        "User/MotorControl/tests/test_torque_startup.c",
        "User/MotorControl/CascadeControl/cascade_control.c",
        "User/MotorAlgorithms/motion_param.c",
        "User/MotorControl/PidManager/motor_pid_autotune.c",
    ),
}
with tempfile.TemporaryDirectory(prefix="jointmotor-current-aw-") as directory:
    temp = Path(directory)
    (temp / "arm_math.h").write_text(
        "#pragma once\n#include <math.h>\n#define arm_sin_f32 sinf\n#define arm_cos_f32 cosf\n",
        encoding="utf-8")
    args = [compiler, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-DJM_BOARD_V1",
            "-DJM_ENABLE_BODE_SWEEP=1", "-I" + str(temp), "-include",
            str(root / "User/MotorControl/tests/speed_limit_host_stubs.h")]
    args += ["-I" + str(root / path) for path in (
        "User/MotorControl/ControlProcess", "User/MotorControl/CascadeControl",
        "User/MotorControl/PidManager", "User/AppServices/StateMachine",
        "User/AppServices/FaultManager", "User/MotorAlgorithms", "User/DataHub",
        "User/Common", "User/Config", "User/Devices", "User/Driver", "User/MotorCalibration")]
    for name, sources in targets.items():
        executable = temp / (name + ".exe")
        build = subprocess.run(args + [str(root / p) for p in (*sources, *common_sources)]
                               + ["-o", str(executable)], capture_output=True, text=True,
                               encoding="utf-8", errors="replace")
        if build.returncode:
            print(build.stdout + build.stderr, end="")
            raise SystemExit(build.returncode)
        result = subprocess.run([str(executable)], capture_output=True, text=True,
                                encoding="utf-8", errors="replace")
        print(result.stdout + result.stderr, end="", flush=True)
        if result.returncode:
            raise SystemExit(result.returncode)
