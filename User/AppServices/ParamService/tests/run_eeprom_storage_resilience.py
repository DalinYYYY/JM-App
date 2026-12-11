"""End-to-end host regression for dual-slot EEPROM storage and I2C recovery."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[4]
compiler = os.environ.get('CLANG') or shutil.which('clang')
if not compiler:
    raise SystemExit('clang is required')

headers = {
    'stm32g4xx_hal.h': '#pragma once\n#include <stdint.h>\n',
    'drv_gpio.h': '#pragma once\n',
    'drv_flash_g4.h': '''#pragma once
#include "drv_config.h"
#include <stdint.h>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t u64;
#define FLASH_ERR_OK 0
u8 drv_flash_read(u32 addr, u64 *data, u32 size);
u8 drv_flash_write(u32 addr, u64 *data, u16 size);
''',
    'assert_report.h': '#pragma once\n#include <assert.h>\n#define assert_report(x) assert(x)\n',
}

dirs = [
    'User/DataHub',
    'User/Common',
    'User/Config',
    'User/Devices',
    'User/Driver',
    'User/AppServices/ParamService',
    'User/AppServices/FaultManager',
    'User/MotorAlgorithms',
    'User/Protocol/joint_proto',
]

sources = [
    'User/DataHub/motor_info.c',
    'User/Config/motor_profile.c',
    'User/Common/utils.c',
    'User/Devices/dev_eeprom.c',
    'User/AppServices/ParamService/motor_info_storage.c',
]

with tempfile.TemporaryDirectory(prefix='jointmotor-eeprom-resilience-') as work:
    out = Path(work)
    for name, text in headers.items():
        (out / name).write_text(text, encoding='utf-8')
    exe = out / 'eeprom_resilience.exe'
    args = [
        compiler, '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror',
        '-Wno-unused-function', '-Wno-unused-const-variable',
        '-D_CRT_SECURE_NO_WARNINGS', '-DSTM32G474xx', '-DJM_BOARD_V2',
        '-I' + str(out),
    ]
    args += ['-I' + str(root / d) for d in dirs]
    args += [str(Path(__file__).with_name('test_eeprom_storage_resilience.c'))]
    args += [str(root / s) for s in sources] + ['-o', str(exe)]
    result = subprocess.run(args, cwd=root, capture_output=True)
    if result.returncode:
        print((result.stdout + result.stderr).decode('utf-8', errors='replace'))
        raise SystemExit(result.returncode)
    subprocess.run([str(exe)], cwd=root, check=True)
