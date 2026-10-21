"""Host regression for calibration progress, L5 sampling, FOC, Flash and cascade.

The baseline fixture supplies prescribed phase currents and encoder motion;
the method suite also exercises a PMSM plant with production FOC, PLL and PID.
These check coordinate consistency, persistence and modeled control behavior;
they cannot establish physical speed ripple after calibration. The source at the known
buggy revision is also run as a negative control, including after this fix is
committed, to reproduce the forced-frame near-zero table.
Progress checks execute the real manager/L2/L3/L7 with prescribed feedback.
"""
from pathlib import Path
import os
import re
import shutil
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[3]
compiler = os.environ.get("CLANG") or shutil.which("clang")
if not compiler:
    raise SystemExit("clang is required for the host regression")

# SFOC_V2 is normally supplied as a submodule.  The main V1 checkout also
# carries the same CMSIS-DSP sources, so keep this regression runnable after a
# submodule-pruned checkout (the board macro only selects configuration headers).
board_dir = "SFOC_V2" if (root / "Board/SFOC_V2/Drivers/CMSIS/DSP/Source/FastMathFunctions/arm_sin_f32.c").is_file() else "V1"
board_macro = "JM_BOARD_SFOC_V2" if board_dir == "SFOC_V2" else "JM_BOARD_V1"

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
    "arm_math.h": """#pragma once
#include <stdint.h>
#include <math.h>
typedef float float32_t;
#define FAST_MATH_TABLE_SIZE 512
float32_t arm_sin_f32(float32_t x);
float32_t arm_cos_f32(float32_t x);
""",
    "arm_common_tables.h": "#pragma once\n#include \"arm_math.h\"\nextern const float32_t sinTable_f32[FAST_MATH_TABLE_SIZE + 1];\n",
    "dev_motor.h": r"""
#pragma once
#include <stddef.h>
#include "foc_core.h"
struct host_phase { float lpf_alpha; void (*update)(struct host_phase *); };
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
    struct { float slide_rad_s, ele_radian, acceleration; unsigned poles; } motor_param;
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
    "User/MotorAlgorithms/motion_param.c",
    f"Board/{board_dir}/Drivers/CMSIS/DSP/Source/FastMathFunctions/arm_sin_f32.c",
    f"Board/{board_dir}/Drivers/CMSIS/DSP/Source/FastMathFunctions/arm_cos_f32.c",
]
with tempfile.TemporaryDirectory(prefix="jointmotor-cogging-") as task_dir:
    out = Path(task_dir)
    for name, contents in headers.items():
        (out / name).write_text(contents, encoding="utf-8")
    # Use the board's actual CMSIS implementation/table, including interpolation.
    tables = (root / f"Board/{board_dir}/Drivers/CMSIS/DSP/Source/CommonTables/arm_common_tables.c").read_text(encoding="utf-8")
    sine_table = re.search(r"const\s+float32_t\s+sinTable_f32\s*\[FAST_MATH_TABLE_SIZE\s*\+\s*1\]\s*=\s*\{.*?\};", tables, re.S)
    assert sine_table is not None
    table_source = out / "host_sine_table.c"
    table_source.write_text('#include "arm_math.h"\n' + sine_table.group() + '\n', encoding="utf-8")
    sources.append(str(table_source))
    # Run the actual callback without importing the MCU-wide runtime/motor loop.
    # The generated include is verbatim production code, never a second implementation.
    ops_source = (root / "User/Protocol/joint_proto/jm_proto_ops.c").read_text(encoding="utf-8")
    callback_start = ops_source.index("static jm_err_e app_cogging_result(")
    callback_end = ops_source.index("\n}\n#endif", callback_start) + len("\n}")
    (out / "cogging_protocol_callback.inc").write_text(ops_source[callback_start:callback_end], encoding="utf-8")
    args = [compiler, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
            "-Wno-unused-function", "-Wno-unused-const-variable", "-Wno-unused-variable",
            "-D_CRT_SECURE_NO_WARNINGS", f"-D{board_macro}",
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
        if name == "baseline":
            # Only the historical forced-frame source needs these obsolete knobs.
            feature_args += ["-DCALIB_CFG_L5_COG_HOLD_CURRENT=0.15f",
                             "-DCALIB_CFG_L5_COG_VOLTAGE_MUL=2.0f",
                             "-DCALIB_CFG_L5_COG_SLIP_RATIO=0.25f",
                             "-DCALIB_CFG_L5_COG_SLIP_TICKS=6000u"]
        result = subprocess.run(args + feature_args + [str(root / "User/MotorCalibration/tests" / fixture)] +
                                [str(root / item) for item in sources] +
                                [str(calibration), "-o", str(exe)], cwd=root, capture_output=True)
        if result.returncode:
            print((result.stdout + result.stderr).decode("utf-8", errors="replace"))
            raise SystemExit(result.returncode)
        if name == "fixed" and any(item in sys.argv for item in ("--qh", "--quality", "--crawl", "--user", "--settle")):
            subprocess.run([str(exe), sys.argv[1]], cwd=root, check=True)
            raise SystemExit(0)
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
                                "calib_level7_auto.c")] +
                             [str(root / f"Board/{board_dir}/Drivers/CMSIS/DSP/Source/FastMathFunctions" / name)
                             for name in ("arm_sin_f32.c", "arm_cos_f32.c")] +
                            [str(table_source), "-o", str(exe)],
                            cwd=root, capture_output=True)
    if result.returncode:
        print((result.stdout + result.stderr).decode("utf-8", errors="replace"))
        raise SystemExit(result.returncode)
    subprocess.run([str(exe)], cwd=root, check=True)

    # Exercise the actual changed voltage function and AC estimator with an RL fixture.
    hardware_source = (root / "User/MotorCalibration/calib_hw.c").read_text(encoding="utf-8")
    start = hardware_source.index("void calib_hw_apply_ac_injection(")
    end = hardware_source.index("\n}", start) + len("\n}")
    (out / "ac_injection_under_test.inc").write_text(hardware_source[start:end], encoding="utf-8")
    ac_fixture = out / "cmsis_ac_injection_test.c"
    ac_fixture.write_text(r"""/* Compare the actual CMSIS voltage function/AC estimator with libm on an RL fixture.
 * This checks numerical regression, not physical deadtime, ADC timing or motor accuracy. */
#include "calib_hw.h"
#include "calib_config.h"
#include "calib_config_runtime.h"
#include "calib_ac_injection.h"
#include "dev_motor.h"
#include "arm_math.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static dev_motor_t motor;
static float resistance, inductance, frequency;
static double model_current, previous_voltage, decay;
static float max_voltage_delta;
static unsigned use_reference;
static float last_voltage;

float calib_cfg_ac_inject_dc_v(void) { return 0.75f; }
float calib_cfg_ac_inject_amp_v(void) { return 0.3f; }
float calib_cfg_ac_inject_freq_hz(void) { return frequency; }
uint32_t calib_cfg_ac_inject_warmup_ticks(void)
{ return (uint32_t)(10.0f * inductance / resistance * CALIB_TICKS_PER_SEC); }
uint32_t calib_cfg_ac_inject_total_ticks(void)
{ return (uint32_t)((float)CALIB_CFG_AC_INJECT_CYCLES * CALIB_TICKS_PER_SEC / frequency + 0.5f); }

void calib_hw_apply_voltage(calib_hw_session_t *s, float ud, float uq, float theta)
{
    (void)s; (void)uq; (void)theta;
    model_current = model_current * decay + previous_voltage / resistance * (1.0 - decay);
    previous_voltage = ud;
    last_voltage = ud;
}

/* Rename the verbatim production function so the wrapper can select a reference. */
#define calib_hw_apply_ac_injection cmsis_apply_ac_injection
#include "ac_injection_under_test.inc"
#undef calib_hw_apply_ac_injection

void calib_hw_apply_ac_injection(calib_hw_session_t *s, float dc, float ac,
                                 float hz, uint32_t tick, float theta)
{
    float t = (float)tick / CALIB_TICKS_PER_SEC;
    float reference = dc + ac * sinf(2.0f * 3.14159265f * hz * t);
    if (use_reference)
        calib_hw_apply_voltage(s, reference, 0.0f, theta);
    else
    {
        cmsis_apply_ac_injection(s, dc, ac, hz, tick, theta);
        float delta = fabsf(last_voltage - reference);
        if (delta > max_voltage_delta) max_voltage_delta = delta;
    }
}

static void measure(struct foc *foc) { foc->i_dq.d = (float)model_current; }
static void park(struct foc *foc) { (void)foc; }

static void identify(unsigned reference, float *r, float *ld)
{
    use_reference = reference;
    model_current = previous_voltage = 0.0;
    decay = exp(-(double)resistance / inductance / CALIB_TICKS_PER_SEC);
    memset(&motor, 0, sizeof(motor));
    motor.foc.clarke = measure;
    motor.foc.park = park;
    calib_hw_session_t session = {0};
    session.motor = &motor;
    calib_ac_injection_t ctx;
    calib_ac_injection_init(&ctx, &session);
    while (ctx.tick < ctx.total_ticks) calib_ac_injection_poll(&ctx);
    calib_ac_injection_result(&ctx, r, ld);
    assert(isfinite(*r) && isfinite(*ld) && *r > 0.0f && *ld > 0.0f);
}

int main(void)
{
    const float cases[][2] = {
        {0.02f, 0.00002f}, {0.08f, 0.0005f}, {0.05f, 0.00005f},
        {0.3f, 0.0001f}, {0.02f, 0.005f}, {0.4f, 0.01f},
    };
    float max_r_change = 0.0f, max_ld_change = 0.0f;
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        resistance = cases[i][0]; inductance = cases[i][1];
        frequency = 1.0f / (2.0f * 3.14159265358979f * (inductance / resistance));
        if (frequency < 5.0f) frequency = 5.0f;
        if (frequency > 200.0f) frequency = 200.0f;
        float base_r, base_ld, actual_r, actual_ld;
        identify(1, &base_r, &base_ld);
        identify(0, &actual_r, &actual_ld);
        float r_change = fabsf(actual_r - base_r) / base_r;
        float ld_change = fabsf(actual_ld - base_ld) / base_ld;
        if (r_change > max_r_change) max_r_change = r_change;
        if (ld_change > max_ld_change) max_ld_change = ld_change;
        assert(r_change < 0.001f && ld_change < 0.001f);
    }
    assert(max_voltage_delta < 0.0001f);
    printf("PASS actual CMSIS AC injection: six RL cases, max voltage delta=%.9g V, R change=%.6g%%, Ld change=%.6g%%\n",
           max_voltage_delta, max_r_change * 100.0f, max_ld_change * 100.0f);
    return 0;
}
""", encoding="utf-8")
    exe = out / "cmsis-ac-injection.exe"
    result = subprocess.run(args + [str(ac_fixture),
                            str(root / "User/MotorCalibration/calib_ac_injection.c"),
                            str(root / f"Board/{board_dir}/Drivers/CMSIS/DSP/Source/FastMathFunctions/arm_sin_f32.c"),
                            str(root / f"Board/{board_dir}/Drivers/CMSIS/DSP/Source/FastMathFunctions/arm_cos_f32.c"),
                            str(table_source), "-o", str(exe)], cwd=root, capture_output=True)
    if result.returncode:
        print((result.stdout + result.stderr).decode("utf-8", errors="replace"))
        raise SystemExit(result.returncode)
    subprocess.run([str(exe)], cwd=root, check=True)
