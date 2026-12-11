"""Compile the complete production module with board/ADC stubs."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import re

root = Path(__file__).resolve().parents[3]
tests = Path(__file__).resolve().parent
compiler = shutil.which('clang')
if not compiler:
    raise SystemExit('clang is required')
with tempfile.TemporaryDirectory(prefix='jointmotor-power-') as folder:
    exe = Path(folder) / 'power_monitor.exe'
    args = [compiler, '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror',
            '-include', str(tests / 'power_monitor_host_stubs.h')]
    args += ['-I'+str(root / p) for p in ('User/Devices', 'User/Driver', 'User/Config', 'User/Common')]
    args += [str(root / 'User/Devices/dev_power_monitor.c'), str(tests / 'test_power_monitor.c'), '-o', str(exe)]
    result = subprocess.run(args, capture_output=True, text=True, encoding='utf-8', errors='replace')
    if result.returncode:
        raise SystemExit(result.stdout + result.stderr)
    subprocess.run([str(exe)], check=True)
    source = (root / 'User/MotorControl/CascadeControl/motor_loop.c').read_text(encoding='utf-8-sig')
    masked = re.sub(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"',
                    lambda m: ' '*len(m.group()), source, flags=re.S)
    match = re.search(r'void motor_loop_isr\s*\(void\)\s*\{', masked)
    depth = 1
    end = match.end()
    while depth:
        depth += (masked[end]=='{') - (masked[end]=='}')
        end += 1
    (Path(folder)/'power_pipeline_under_test.inc').write_text(source[match.start():end], encoding='utf-8')
    args += ['-I'+folder]
    args[args.index(str(tests/'test_power_monitor.c'))] = str(tests/'test_power_pipeline.c')
    for extra in ([], ['-DPHASE_CURRENT_RECONSTRUCT_EN=1u']):
        result = subprocess.run(args + extra, capture_output=True, text=True, encoding='utf-8', errors='replace')
        if result.returncode:
            raise SystemExit(result.stdout + result.stderr)
        subprocess.run([str(exe)], check=True)
