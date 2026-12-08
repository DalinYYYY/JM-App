"""Exercise production detectors, arbitration, state machine and stop ramps offline."""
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

with tempfile.TemporaryDirectory(prefix="jointmotor-hysteresis-") as directory:
    out = Path(directory)
    (out / "main.h").write_text(
        "#pragma once\n#define RESET 0\n#define RCC_FLAG_IWDGRST 0\n"
        "#define __HAL_RCC_GET_FLAG(x) 0\n#define __HAL_RCC_CLEAR_RESET_FLAGS() ((void)0)\n",
        encoding="utf-8")
    (out / "host_stubs.h").write_text(
        "#pragma once\n#include <stdint.h>\n#define __DEV_CONFIG_H__\n"
        "#define USE_DEV_POWER_MONITOR\n#define _DEV_DWT_COUNTER_H_\n"
        "#define __get_PRIMASK() 0u\n#define __disable_irq() ((void)0)\n"
        "#define __set_PRIMASK(x) ((void)(x))\n"
        "void dev_dwt_counter_start(uint8_t slot);\nvoid dev_dwt_counter_stop(uint8_t slot);\n"
        "#define DEV_DWT_IRQ_START(index) ((void)0)\n#define DEV_DWT_IRQ_STOP(index) ((void)0)\n"
        "#define DEV_DWT_MODULE_START(index) dev_dwt_counter_start(index)\n"
        "#define DEV_DWT_MODULE_STOP(index) dev_dwt_counter_stop(index)\n"
        "#define DEV_DWT_PROFILE_START(index) ((void)0)\n#define DEV_DWT_PROFILE_STOP(index) ((void)0)\n",
        encoding="utf-8")
    (out / "dev_power_monitor.h").write_text(
        "#pragma once\n#include <stdint.h>\n"
        "typedef enum { PM_CH_TEMP_DRIVER, PM_CH_TEMP_MOTOR } pm_channel_type_e;\n"
        "typedef struct dev_power_monitor {\n"
        "uint32_t (*get_channel_raw)(struct dev_power_monitor *, pm_channel_type_e);\n"
        "} dev_power_monitor_t;\nextern dev_power_monitor_t dev_power_monitor;\n"
        "int dev_power_monitor_has_temp_sensor(pm_channel_type_e type);\n", encoding="utf-8")

    includes = [out, *[root / path for path in (
        "User/AppServices/FaultManager", "User/AppServices/StateMachine",
        "User/AppServices/ThreadManager", "User/MotorControl/ControlProcess",
        "User/MotorControl/PidManager", "User/MotorControl/CascadeControl",
        "User/MotorCalibration", "User/MotorAlgorithms", "User/DataHub", "User/Common",
        "User/Config", "User/Devices", "User/Driver", "User/Protocol/joint_proto")]]
    shared = [root / path for path in (
        "User/AppServices/FaultManager/tests/test_protection_hysteresis.c",
        "User/AppServices/StateMachine/system_state.c", "User/Config/motor_profile.c",
        "User/DataHub/motor_info.c", "User/DataHub/motor_param.c",
        "User/MotorControl/ControlProcess/motor_control.c",
        "User/MotorControl/ControlProcess/ctrl_transition.c",
        "User/MotorControl/ControlProcess/ctrl_transition_mgr.c",
        "User/MotorControl/ControlProcess/ctrl_transition_profile.c",
        "User/MotorControl/PidManager/motor_pid_profile.c", "User/Common/pid_core.c")]
    shared += list((root / "User/MotorControl/Modes").glob("*.c"))
    faults = root / "User/AppServices/FaultManager"
    fault_sources = [faults / name for name in (
        "fault_manager.c", "fault_def.c", "fault_detect_slow.c", "fault_detect_fast.c")]

    for variant in ("production", "optional_detectors_enabled"):
        if variant != "production":
            # Copy verbatim production sources so their quoted header includes use
            # this isolated flag variant. The reserved metadata stays reserved.
            for source in [*fault_sources, faults / "fault_manager.h", faults / "fault_def.h"]:
                shutil.copy2(source, out / source.name)
            header = (out / "fault_manager.h").read_text(encoding="utf-8-sig")
            header, count = re.subn(r"(#define FAULT_DET_EN_(?:ALGO_DIVERGE|VBUS_MID|SOFT_LIMIT)\s+)0u", r"\g<1>1u", header)
            assert count == 3
            (out / "fault_manager.h").write_text(header, encoding="utf-8")
            fault_sources = [out / source.name for source in fault_sources]
        exe = out / (variant + ".exe")
        args = [compiler, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                "-Wno-unused-function", "-Wno-unused-local-typedef", "-Wno-unused-const-variable",
                "-D_CRT_SECURE_NO_WARNINGS", "-DJM_BOARD_V1", "-DJM_ENABLE_BODE_SWEEP=0",
                "-include", str(out / "host_stubs.h")]
        args += ["-I" + str(path) for path in includes]
        args += [str(path) for path in [*shared, *fault_sources]] + ["-o", str(exe)]
        build = subprocess.run(args, cwd=root, capture_output=True, text=True,
                               encoding="utf-8", errors="replace")
        if build.returncode:
            raise SystemExit(build.stdout + build.stderr)
        result = subprocess.run([str(exe)], capture_output=True, text=True,
                                encoding="utf-8", errors="replace")
        print(f"[{variant}]\n{result.stdout}{result.stderr}", end="", flush=True)
        if result.returncode:
            raise SystemExit(result.returncode)
