"""Host regression for calibration progress, L5 sampling, FOC, Flash and cascade.

The fixture supplies prescribed phase currents and encoder motion, not a motor
plant. It tests coordinate consistency and persistence; it cannot predict the
physical speed ripple after calibration. The calibration source at the known
buggy revision is also run as a negative control, including after this fix is
committed, to reproduce the forced-frame near-zero table.
Progress checks execute the real manager/L2/L3/L7 with prescribed feedback.
"""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[3]
compiler = os.environ.get("CLANG") or shutil.which("clang")
if not compiler:
    raise SystemExit("clang is required for the host regression")

headers = {
    "drv_config.h": r"""
#pragma once
#include <stdint.h>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t u64;
#define USE_FLASH_G4_DRIVER
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t mask);
""",
    "drv_flash_g4.h": r"""
#pragma once
#include "drv_config.h"
#define FLASH_ERR_OK 0
u8 drv_flash_read(u32 addr, u64 *data, u32 size);
u8 drv_flash_write(u32 addr, u64 *data, u16 size);
""",
    "assert_report.h": "#pragma once\n#include <assert.h>\n#define assert_report(x) assert(x)\n",
    "arm_math.h": "#pragma once\n#include <math.h>\n#define arm_sin_f32 sinf\n#define arm_cos_f32 cosf\n",
    "dev_motor.h": r"""
#pragma once
#include <stddef.h>
#include "foc_core.h"
struct host_phase { void (*update)(struct host_phase *); };
struct host_encoder {
    float mechanical_angle;
    void (*update)(struct host_encoder *);
    float (*get_raw_deg)(struct host_encoder *);
    void (*set_dir)(struct host_encoder *, int8_t);
    void (*set_offset)(struct host_encoder *, float);
};
struct host_bridge {
    unsigned ccr[3]; unsigned autoreload;
    void (*set_3pwm)(struct host_bridge *, unsigned, unsigned, unsigned);
};
typedef struct dev_motor {
    struct foc foc;
    struct host_phase phase_current;
    struct host_encoder encoder;
    struct host_bridge half_bridge;
    struct { float slide_rad_s, ele_radian; unsigned poles; } motor_param;
    struct { float current_target, velocity_target, position_target; } target;
    float (*ele_radian_callback)(void);
} dev_motor_t;
""",
    "motor_info_storage.h": "#pragma once\n#include \"motor_info.h\"\nmotor_info_t *motor_info_storage_get(void);\n",
}
include_dirs = [
    "User/MotorCalibration", "User/MotorAlgorithms", "User/DataHub", "User/Common",
    "User/Devices", "User/Config", "User/AppServices/ParamService",
    "User/AppServices/FaultManager", "User/MotorControl/CascadeControl",
    "User/MotorControl/ControlProcess", "User/MotorControl/PidManager",
    "User/Protocol/joint_proto",
]
sources = [
    "User/MotorCalibration/calib_hw.c", "User/MotorAlgorithms/foc_core.c",
    "User/MotorAlgorithms/cogging_comp.c", "User/Devices/dev_flash.c",
    "User/Common/utils.c", "User/DataHub/motor_info.c",
    "User/Config/motor_profile.c",
    "User/MotorControl/CascadeControl/cascade_control.c",
    "User/MotorControl/PidManager/motor_pid_profile.c", "User/Common/pid_core.c",
]
with tempfile.TemporaryDirectory(prefix="jointmotor-cogging-") as task_dir:
    out = Path(task_dir)
    for name, contents in headers.items():
        (out / name).write_text(contents, encoding="utf-8")
    # Run the actual callback without importing the MCU-wide runtime/motor loop.
    # The generated include is verbatim production code, never a second implementation.
    ops_source = (root / "User/Protocol/joint_proto/jm_proto_ops.c").read_text(encoding="utf-8")
    callback_start = ops_source.index("static jm_err_e app_cogging_result(")
    callback_end = ops_source.index("\n}\n#endif", callback_start) + len("\n}")
    (out / "cogging_protocol_callback.inc").write_text(ops_source[callback_start:callback_end], encoding="utf-8")
    args = [compiler, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
            "-Wno-unused-function", "-Wno-unused-const-variable", "-Wno-unused-variable",
            "-D_CRT_SECURE_NO_WARNINGS", "-DJM_BOARD_SFOC_V2",
            "-DMOTOR_LOOP_ENABLE_DEV_DRIVER=0", "-I" + str(out)]
    args += ["-I" + str(root / item) for item in include_dirs]
    for name, calibration, extra in [
        ("fixed", root / "User/MotorCalibration/calib_level5_nonlinear.c", []),
        ("static-enabled", root / "User/MotorCalibration/calib_level5_nonlinear.c", []),
        ("baseline", out / "calib_level5_baseline.c", ["--expect-broken"]),
    ]:
        if name == "baseline":
            original = subprocess.check_output(
                ["git", "show", "29d2d0f:User/MotorCalibration/calib_level5_nonlinear.c"], cwd=root)
            calibration.write_bytes(original)
        exe = out / (name + ".exe")
        fixture = "test_cogging_calibration.c" if name == "baseline" else "test_cogging_methods.c"
        feature_args = ["-DCALIB_CFG_L5_COG_STATIC_ENABLE=1"] if name == "static-enabled" else []
        result = subprocess.run(args + feature_args + [str(root / "User/MotorCalibration/tests" / fixture)] +
                                [str(root / item) for item in sources] +
                                [str(calibration), "-o", str(exe)], cwd=root, capture_output=True)
        if result.returncode:
            print((result.stdout + result.stderr).decode("utf-8", errors="replace"))
            raise SystemExit(result.returncode)
        subprocess.run([str(exe), *extra], cwd=root, check=True)
    for variant, feature_args in (("default", []), ("static-enabled", ["-DCALIB_CFG_L5_COG_STATIC_ENABLE=1"])):
        exe = out / ("manager-" + variant + ".exe")
        result = subprocess.run(args + feature_args + [str(root / "User/MotorCalibration/tests/test_cogging_manager.c"),
                                str(root / "User/MotorCalibration/calib_mgr.c"), "-o", str(exe)],
                                cwd=root, capture_output=True)
        if result.returncode:
            print((result.stdout + result.stderr).decode("utf-8", errors="replace"))
            raise SystemExit(result.returncode)
        subprocess.run([str(exe)], cwd=root, check=True)
    exe = out / "progress.exe"
    result = subprocess.run(args + [str(root / "User/MotorCalibration/tests/test_calib_progress.c")] +
                            [str(root / "User/MotorCalibration" / name) for name in (
                                "calib_mgr.c", "calib_level2_motor.c", "calib_level3_encoder.c",
                                "calib_level7_auto.c")] + ["-o", str(exe)],
                            cwd=root, capture_output=True)
    if result.returncode:
        print((result.stdout + result.stderr).decode("utf-8", errors="replace"))
        raise SystemExit(result.returncode)
    subprocess.run([str(exe)], cwd=root, check=True)
