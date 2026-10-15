"""Run return-to-zero regressions against production C function bodies.

The protocol callback has hardware-heavy includes. Extract its actual function
bodies verbatim, retaining every mode branch, and link real motion/state sources;
the C fixture supplies only peripheral/context stubs. Whole-board ARM builds
separately validate the production translation units and hardware headers.
"""
from pathlib import Path
import atexit
import os
import re
import shutil
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[3]
build_dir = tempfile.TemporaryDirectory(prefix="jointmotor-homing-")
atexit.register(build_dir.cleanup)
out = Path(build_dir.name)
sys.stdout.reconfigure(encoding="utf-8")


def function_body(source, name):
    # Replace comments/literals with spaces to count C braces without changing offsets.
    pattern = r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\''
    masked = re.sub(pattern, lambda m: "".join("\n" if ch == "\n" else " " for ch in m.group()), source, flags=re.S)
    match = re.search(r"(?:^|\n)(?:static\s+)?[A-Za-z_]\w*[ \t]+(?:\*[ \t]*)?" + re.escape(name) + r"\s*\([^{};]*\)\s*\{", masked)
    if match is None:
        raise RuntimeError(f"Production definition not found: {name}")
    start = match.end() - 1
    depth = 0
    for index in range(start, len(masked)):
        depth += (masked[index] == "{") - (masked[index] == "}")
        if depth == 0:
            return source[match.start():index + 1]
    raise RuntimeError(f"Unclosed production definition: {name}")


ops = (root / "User/Protocol/joint_proto/jm_proto_ops.c").read_text(encoding="utf-8-sig")
loop = (root / "User/MotorControl/CascadeControl/motor_loop.c").read_text(encoding="utf-8-sig")
parts = [function_body(loop, name) for name in ("motor_loop_position_required", "motor_loop_set_cmd")]
parts += [function_body(ops, name) for name in ("app_motor_cmd", "app_float_is_finite", "app_mode_is_supported", "app_set_mode")]
parts += [function_body(loop, name) for name in ("motor_loop_update_feedback", "motor_loop_isr")]
(out / "homing_protocol_under_test.inc").write_text("\n\n".join(parts) + "\n", encoding="utf-8")

includes = [out, *[root / item for item in (
    "User/MotorControl/ControlProcess", "User/MotorControl/PidManager", "User/MotorControl/CascadeControl",
    "User/MotorControl/Observer", "User/DataHub", "User/Common", "User/Config", "User/Devices",
    "User/MotorAlgorithms", "User/MotorCalibration", "User/Protocol/joint_proto", "User/AppServices/StateMachine",
    "User/AppServices/FaultManager", "User/AppServices/ParamService", "User/Driver", "Board/V1/Config")]]
sources = [root / "User/MotorControl/tests/test_homing_return_zero.c",
           root / "User/MotorControl/ControlProcess/motor_control.c",
           root / "User/MotorControl/ControlProcess/motor_position.c",
           root / "User/AppServices/StateMachine/system_state.c"]
sources += list((root / "User/MotorControl/Modes").glob("*.c"))
sources += [root / "User/MotorControl/ControlProcess" / name for name in (
    "ctrl_transition.c", "ctrl_transition_mgr.c", "ctrl_transition_profile.c")]
sources += [root / "User/MotorControl/CascadeControl/cascade_control.c",
            root / "User/Config/motor_profile.c",
            root / "User/DataHub/motor_info.c",
            root / "User/DataHub/motor_param.c",
            root / "User/MotorControl/PidManager/motor_pid_profile.c",
            root / "User/Common/pid_core.c",
            root / "User/MotorAlgorithms/motion_param.c",
            root / "User/MotorAlgorithms/multiturn_counter.c"]
compiler = os.environ.get("CLANG") or shutil.which("clang") or r"C:\Program Files\LLVM\bin\clang.exe"
exe = out / "test_homing_return_zero.exe"
args = [compiler, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
        "-Wno-unused-function", "-Wno-unused-const-variable", "-D_CRT_SECURE_NO_WARNINGS",
        "-DJM_BOARD_V1", "-DJM_ENABLE_BODE_SWEEP=0", "-DMOTOR_LOOP_ENABLE_DEV_DRIVER=0"]
args += ["-I" + str(item) for item in includes]
compile_options = args.copy()
args += [str(item) for item in sources] + ["-o", str(exe)]
result = subprocess.run(args, cwd=root, capture_output=True)
compile_log = (result.stdout + result.stderr).decode("utf-8", errors="replace")
(out / "compile.log").write_text(compile_log, encoding="utf-8")
if result.returncode:
    print(compile_log[:12000])
    sys.exit(result.returncode)
result = subprocess.run([str(exe), *sys.argv[1:]], cwd=root, capture_output=True)
log = (result.stdout + result.stderr).decode("utf-8", errors="replace")
(out / "test_results.txt").write_text(log, encoding="utf-8")
print(log, end="")
if result.returncode or sys.argv[1:]:
    sys.exit(result.returncode)

# The shared transition/cascade changes also retain the existing PP/PV/PT/JOG
# and static-mode transition policies. Compile their independent fixtures too.
process = root / "User/MotorControl/ControlProcess"
other_suites = {
    "test_handoff_modes": [root / "User/MotorControl/tests/test_handoff_modes.c",
        *list((root / "User/MotorControl/Modes").glob("*.c")), process / "ctrl_transition_profile.c"],
    "test_transition_mode_switch": [root / "User/MotorControl/tests/test_transition_mode_switch.c",
        *[process / name for name in ("ctrl_transition.c", "ctrl_transition_mgr.c", "ctrl_transition_profile.c")]],
}
for name, suite_sources in other_suites.items():
    suite_exe = out / (name + ".exe")
    result = subprocess.run(compile_options + [str(item) for item in suite_sources] +
                            ["-o", str(suite_exe)], cwd=root, capture_output=True)
    suite_compile_log = (result.stdout + result.stderr).decode("utf-8", errors="replace")
    (out / (name + "_compile.log")).write_text(suite_compile_log, encoding="utf-8")
    if result.returncode:
        print(suite_compile_log[:12000])
        sys.exit(result.returncode)
    result = subprocess.run([str(suite_exe)], cwd=root, capture_output=True)
    suite_log = (result.stdout + result.stderr).decode("utf-8", errors="replace")
    if result.returncode:
        print(suite_log)
        sys.exit(result.returncode)
    line = f"PASS {name} (existing adjacent-mode regressions)\n"
    print(line, end="")
    log += line
(out / "test_results.txt").write_text(log, encoding="utf-8")
