"""Compile real cascade/PID/friction/PLL against the QH8919 #1 configuration."""
from pathlib import Path
import json
import os
import shutil
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[3]
config = root / "UserRead/MotorConfig/QH8919减速器【1号机】_V1.14_20261103.json"
values = {p["code_name"]: p["value"] for p in
          json.loads(config.read_text(encoding="utf-8-sig"))["params"]}
fields = {
    "motor_base.kt": "torque_constant", "motor_base.inertia": "rotor_inertia",
    "motor_base.max_speed": "max_speed", "motor_base.peak_current": "peak_current",
    "gearbox_param.gear_ratio": "gear_ratio",
    "position_loop.position_kp": "kp_p", "position_loop.speed_kp": "kp_s",
    "position_loop.speed_ki": "ki_s",
    "position_loop.speed_integral_limit": "speed_integral_limit",
    "position_loop.friction_coulomb": "friction_coulomb",
    "position_loop.friction_viscous": "friction_viscous",
}
sys.stdout.reconfigure(encoding="utf-8")
compiler = os.environ.get("CLANG") or shutil.which("clang")
if not compiler:
    raise SystemExit("clang is required")
with tempfile.TemporaryDirectory(prefix="jointmotor-position-hold-") as directory:
    temp = Path(directory)
    (temp / "position_hold_config.inc").write_text("\n".join(
        f"p.{field} = {float(values[key]):.12e}f;" for field, key in fields.items()), encoding="utf-8")
    (temp / "arm_math.h").write_text(
        "#pragma once\n#include <math.h>\n#define arm_sin_f32 sinf\n#define arm_cos_f32 cosf\n", encoding="utf-8")
    args = [compiler, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-DJM_BOARD_V1",
            "-I" + str(temp), "-include", str(root / "User/MotorControl/tests/speed_limit_host_stubs.h")]
    args += ["-I" + str(root / p) for p in (
        "User/MotorControl/ControlProcess", "User/MotorControl/CascadeControl",
        "User/MotorControl/PidManager", "User/AppServices/StateMachine",
        "User/AppServices/FaultManager", "User/MotorAlgorithms", "User/DataHub",
        "User/Common", "User/Config", "User/Devices", "User/Driver",
        "User/MotorCalibration", "User/Protocol/joint_proto")]
    args += [str(root / p) for p in (
        "User/MotorControl/tests/test_position_hold.c",
        "User/MotorControl/CascadeControl/cascade_control.c",
        "User/MotorControl/PidManager/motor_pid_profile.c",
        "User/MotorAlgorithms/friction_comp.c", "User/MotorAlgorithms/motion_param.c",
        "User/Common/pid_core.c")]
    exe = temp / "position_hold.exe"
    build = subprocess.run(args + ["-o", str(exe)], capture_output=True, text=True, encoding="utf-8", errors="replace")
    if build.returncode:
        print(build.stdout + build.stderr)
        raise SystemExit(build.returncode)
    result = subprocess.run([str(exe)], capture_output=True, text=True, encoding="utf-8", errors="replace")
    print(result.stdout + result.stderr, end="")
    raise SystemExit(result.returncode)
