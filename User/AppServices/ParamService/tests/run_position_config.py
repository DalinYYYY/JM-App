"""Exercise production zero command, coordinate commit and EEPROM service on host."""
from pathlib import Path
import os
import re
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[4]


def function_body(source, name):
    pattern = r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\''
    masked = re.sub(pattern, lambda m: ''.join('\n' if c == '\n' else ' ' for c in m.group()), source, flags=re.S)
    match = re.search(r'(?:^|\n)(?:static\s+)?[A-Za-z_]\w*[ \t]+(?:\*[ \t]*)?' + re.escape(name) + r'\s*\([^{};]*\)\s*\{', masked)
    if match is None:
        raise RuntimeError(f'Production function missing: {name}')
    depth = 0
    for i in range(match.end() - 1, len(masked)):
        depth += (masked[i] == '{') - (masked[i] == '}')
        if depth == 0:
            return source[match.start():i + 1]
    raise RuntimeError(f'Unclosed production function: {name}')


headers = {
    'drv_config.h': '#pragma once\n#include <stdint.h>\ntypedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t u64;\n#define USE_FLASH_G4_DRIVER\n',
    'drv_flash_g4.h': '#pragma once\n#include "drv_config.h"\n#define FLASH_ERR_OK 0\nu8 drv_flash_read(u32, u64 *, u32);\nu8 drv_flash_write(u32, u64 *, u16);\n',
    'assert_report.h': '#pragma once\n#include <assert.h>\n#define assert_report(x) assert(x)\n',
    'dev_eeprom.h': '''#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef struct dev_eeprom {
 uint32_t total_size;
 bool (*is_ready)(struct dev_eeprom *);
 int (*read)(struct dev_eeprom *, uint32_t, uint8_t *, uint32_t);
 int (*write)(struct dev_eeprom *, uint32_t, const uint8_t *, uint32_t);
} dev_eeprom_t;
''',
    'motor_loop.h': '''#pragma once
#include "system_state.h"
#include "motor_position.h"
#include "cascade_control.h"
typedef struct {
 system_state_t sys;
 motor_position_t position;
 bool position_config_busy;
 cascade_ctrl_t cascade;
 struct {
  struct { float slide_rad_s; } motor_param;
  struct host_encoder {
   void (*set_offset)(struct host_encoder *, float);
   void (*set_dir)(struct host_encoder *, int8_t);
  } encoder;
 } motor;
} motor_loop_t;
motor_loop_t *motor_loop_get(void);
''',
}
ops = (root / 'User/Protocol/joint_proto/jm_proto_ops.c').read_text(encoding='utf-8-sig')
loop = (root / 'User/MotorControl/CascadeControl/motor_loop.c').read_text(encoding='utf-8-sig')
parts = [function_body(ops, name) for name in ('app_float_is_finite', 'app_position_stopped_check', 'app_position_idle_check')]
parts += [function_body(loop, name) for name in ('motor_loop_position_load', 'motor_loop_position_resync',
          'motor_loop_position_shift_limits', 'motor_loop_position_reload', 'motor_loop_position_commit_zero')]
parts += [function_body(ops, name) for name in ('mi_dispatch_to_err', 'app_motor_info_fault_pid',
          'app_motor_info_sync_fault_cfg', 'app_position_info_pid',
          'app_position_sync_info', 'app_motor_info_write', 'app_motor_info_write_bulk',
          'app_motor_info_reset', 'app_motor_info_save', 'app_param_commit', 'app_position_config')]
dirs = ['User/DataHub', 'User/Common', 'User/Config', 'User/Devices', 'User/MotorAlgorithms', 'User/MotorCalibration',
        'User/AppServices/ParamService', 'User/AppServices/FaultManager', 'User/AppServices/StateMachine',
        'User/MotorControl/ControlProcess', 'User/MotorControl/CascadeControl', 'User/MotorControl/PidManager',
        'User/Protocol/joint_proto']
sources = ['User/DataHub/motor_info.c', 'User/Config/motor_profile.c', 'User/Common/utils.c',
           'User/AppServices/ParamService/motor_info_storage.c', 'User/MotorControl/ControlProcess/motor_position.c',
           'User/MotorAlgorithms/multiturn_counter.c']
compiler = os.environ.get('CLANG') or shutil.which('clang')
if not compiler:
    raise SystemExit('clang is required')
with tempfile.TemporaryDirectory(prefix='jointmotor-position-') as work:
    out = Path(work)
    for name, text in headers.items():
        (out / name).write_text(text, encoding='utf-8')
    (out / 'position_protocol_under_test.inc').write_text('\n\n'.join(parts), encoding='utf-8')
    source_paths = [root / s for s in sources]
    exe = out / 'position_config.exe'
    args = [compiler, '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
            '-Wno-unused-const-variable', '-D_CRT_SECURE_NO_WARNINGS', '-DJM_BOARD_V1', '-I' + str(out)]
    args += ['-I' + str(root / d) for d in dirs]
    args += [str(Path(__file__).with_name('test_position_config.c'))]
    args += [str(s) for s in source_paths] + ['-o', str(exe)]
    result = subprocess.run(args, cwd=root, capture_output=True)
    if result.returncode:
        print((result.stdout + result.stderr).decode('utf-8', errors='replace'))
        raise SystemExit(result.returncode)
    raise SystemExit(subprocess.run([str(exe)], cwd=root).returncode)
