"""Offline access, reset and storage regression using production C code."""
from pathlib import Path
import os
import re
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[4]
compiler = os.environ.get('CLANG') or shutil.which('clang')
if not compiler:
    raise SystemExit('clang is required')

def function_body(source, name):
    pattern = r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\''
    masked = re.sub(pattern, lambda m: ''.join('\n' if c == '\n' else ' ' for c in m.group()), source, flags=re.S)
    match = re.search(r'(?:^|\n)(?:static\s+)?[A-Za-z_]\w*[ \t]+(?:\*[ \t]*)?' + re.escape(name) + r'\s*\([^{};]*\)\s*\{', masked)
    if not match:
        raise RuntimeError(f'Production function missing: {name}')
    depth = 0
    for i in range(match.end() - 1, len(masked)):
        depth += (masked[i] == '{') - (masked[i] == '}')
        if depth == 0:
            return source[match.start():i + 1]
    raise RuntimeError(f'Unclosed function: {name}')

headers = {
    'drv_config.h': '''#pragma once
#include <stdint.h>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t u64;
#define USE_FLASH_G4_DRIVER
''',
    'drv_flash_g4.h': '''#pragma once
#include "drv_config.h"
#define FLASH_ERR_OK 0
u8 drv_flash_read(u32 addr, u64 *data, u32 size);
u8 drv_flash_write(u32 addr, u64 *data, u16 size);
''',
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
#include <stdbool.h>
#include "motor_position.h"
typedef struct { unsigned unused; } host_smooth_t;
typedef struct { host_smooth_t smooth_cfg; } host_transition_t;
typedef struct { bool position_config_busy; motor_position_t position; struct { host_transition_t trans_mgr; } sys; } host_loop_t;
host_loop_t *motor_loop_get(void);
void motor_loop_position_invalidate(bool reset);
''',
}
dirs = ['User/DataHub', 'User/Common', 'User/Config', 'User/Devices',
        'User/AppServices/ParamService', 'User/AppServices/FaultManager',
        'User/MotorControl/ControlProcess', 'User/MotorControl/CascadeControl',
        'User/MotorControl/PidManager', 'User/MotorAlgorithms', 'User/Protocol/joint_proto']
sources = ['User/DataHub/motor_info.c', 'User/Config/motor_profile.c',
           'User/AppServices/ParamService/motor_info_storage.c',
           'User/AppServices/ParamService/motor_info_calib.c', 'User/Common/utils.c']
ops = (root / 'User/Protocol/joint_proto/jm_proto_ops.c').read_text(encoding='utf-8-sig')
parts = [function_body(ops, name) for name in (
    'mi_dispatch_to_err', 'app_motor_info_fault_pid', 'app_motor_info_sync_fault_cfg',
    'app_motor_info_write', 'app_motor_info_write_bulk',
    'app_motor_info_reset', 'app_smooth_cfg_set')]
table = re.search(r'static const \w+ s_smooth_pid_to_info[^=]*=\s*\{.*?\};', ops, re.S)
assert table is not None
with tempfile.TemporaryDirectory(prefix='jointmotor-readonly-') as work:
    out = Path(work)
    for name, text in headers.items():
        (out / name).write_text(text, encoding='utf-8')
    (out / 'readonly_protocol_under_test.inc').write_text(table.group() + '\n\n' + '\n\n'.join(parts), encoding='utf-8')
    exe = out / 'readonly.exe'
    args = [compiler, '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror',
            '-Wno-unused-function', '-Wno-unused-const-variable', '-D_CRT_SECURE_NO_WARNINGS',
            '-DJM_BOARD_V1', '-I' + str(out)]
    args += ['-I' + str(root / d) for d in dirs]
    args += [str(Path(__file__).with_name('test_motor_info_readonly.c'))]
    args += [str(root / s) for s in sources] + ['-o', str(exe)]
    result = subprocess.run(args, cwd=root, capture_output=True)
    if result.returncode:
        print((result.stdout + result.stderr).decode('utf-8', errors='replace'))
        raise SystemExit(result.returncode)
    subprocess.run([str(exe)], cwd=root, check=True)
