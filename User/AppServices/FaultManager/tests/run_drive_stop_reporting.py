"""Real current-loop guards, fault records/history and ISR reporting; no board access."""
from pathlib import Path
import os
import re
import shutil
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[4]
compiler = os.environ.get("CLANG") or shutil.which("clang")
if not compiler:
    raise SystemExit("clang is required")
sys.stdout.reconfigure(encoding="utf-8")
with tempfile.TemporaryDirectory(prefix="jointmotor-drive-stop-") as directory:
    temp = Path(directory)
    (temp / "arm_math.h").write_text(
        "#pragma once\n#include <math.h>\n#define arm_sin_f32 sinf\n#define arm_cos_f32 cosf\n", encoding="utf-8")
    (temp / "main.h").write_text(
        "#pragma once\n#define RESET 0\n#define RCC_FLAG_IWDGRST 0\n"
        "#define __HAL_RCC_GET_FLAG(x) 0\n#define __HAL_RCC_CLEAR_RESET_FLAGS() ((void)0)\n", encoding="utf-8")
    (temp / "irq_stubs.h").write_text(
        "#pragma once\n#include <stdint.h>\n#define __get_PRIMASK() 0u\n"
        "#define __disable_irq() ((void)0)\n#define __set_PRIMASK(x) ((void)(x))\n", encoding="utf-8")
    loop = (root / "User/MotorControl/CascadeControl/motor_loop.c").read_text(encoding="utf-8-sig")
    start = loop.index("\tif (m->current.protection_fault != 0u)", loop.index("void motor_loop_isr"))
    end = loop.index("\n#if (MOTOR_LOOP_ENABLE_DEV_DRIVER)", start)
    (temp / "drive_stop_under_test.inc").write_text(
        "static void submit_drive_stop(host_loop_t *m) {\n" +
        loop[start:end] + "\n}\n", encoding="utf-8")
    protocol = (root / "User/Protocol/joint_proto/jm_proto_ops.c").read_text(encoding="utf-8-sig")
    start = protocol.index("static jm_err_e app_enable_calibration_check(void)")
    end = protocol.index("\n}", start) + 2
    (temp / "calibrated_enable_under_test.inc").write_text(protocol[start:end], encoding="utf-8")
    args = [compiler, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
            "-Wno-unused-local-typedef", "-DJM_BOARD_V1", "-I" + str(temp),
            "-include", str(temp / "irq_stubs.h"), "-include",
            str(root / "User/MotorControl/tests/speed_limit_host_stubs.h")]
    args += ["-I" + str(root / p) for p in (
        "User/MotorControl/ControlProcess", "User/MotorControl/CascadeControl",
        "User/MotorControl/PidManager", "User/AppServices/StateMachine",
        "User/AppServices/FaultManager", "User/MotorAlgorithms", "User/DataHub",
        "User/Common", "User/Config", "User/Devices", "User/Driver", "User/MotorCalibration",
        "User/Protocol/joint_proto")]
    args += [str(root / p) for p in (
        "User/AppServices/FaultManager/tests/test_drive_stop_reporting.c",
        "User/AppServices/FaultManager/fault_manager.c", "User/AppServices/FaultManager/fault_def.c",
        "User/MotorControl/CascadeControl/current_loop.c",
        "User/MotorControl/PidManager/motor_pid_profile.c", "User/Common/pid_core.c",
        "User/MotorAlgorithms/foc_core.c", "User/MotorAlgorithms/foc_decoupling.c")]
    header = (root / "User/AppServices/FaultManager/fault_manager.h").read_text(encoding="utf-8-sig")
    for variant in ("production", "algo_guard_enabled"):
        if variant != "production":
            enabled_header, count = re.subn(r"(#define FAULT_DET_EN_ALGO_DIVERGE\s+)0u", r"\g<1>1u", header)
            assert count == 1
            (temp / "fault_manager.h").write_text(enabled_header, encoding="utf-8")
        exe = temp / (variant + ".exe")
        build = subprocess.run(args + ["-o", str(exe)], capture_output=True, text=True,
                               encoding="utf-8", errors="replace")
        if build.returncode:
            raise SystemExit(build.stdout + build.stderr)
        result = subprocess.run([str(exe)], capture_output=True, text=True,
                                encoding="utf-8", errors="replace")
        print(f"[{variant}]\n{result.stdout}{result.stderr}", end="", flush=True)
        if result.returncode:
            raise SystemExit(result.returncode)
