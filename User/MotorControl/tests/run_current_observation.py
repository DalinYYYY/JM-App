"""Host regression of actual observer/communication bodies; no board access."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[3]


def function(source, name):
    masked = re.sub(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"',
        lambda m: "".join("\n" if c == "\n" else " " for c in m.group()), source, flags=re.S)
    m = re.search(r'(?:^|\n)(?:static\s+)?[A-Za-z_]\w*\s+'+name+r'\s*\([^{};]*\)\s*\{', masked)
    if not m:
        raise ValueError(name)
    depth = 0
    for i in range(m.end()-1,len(masked)):
        depth += (masked[i] == '{') - (masked[i] == '}')
        if depth == 0:
            return source[m.start():i+1]
    raise ValueError(name)


observer = (root/'User/MotorControl/CascadeControl/motor_observer.c').read_text(encoding='utf-8-sig')
commun = (root/'User/AppServices/ParamService/jm_host_commun.c').read_text(encoding='utf-8-sig')
with tempfile.TemporaryDirectory(prefix='jointmotor-observer-') as directory:
    temp = Path(directory)
    (temp/'observer_under_test.inc').write_text('\n'.join(function(observer,n) for n in
        ('observer_velocity_ref','observer_publish_runtime','motor_observer_snapshot_read')),encoding='utf-8')
    (temp/'debug_mapping_under_test.inc').write_text(function(commun,'jm_host_commun_update_debug'),encoding='utf-8')
    args = [shutil.which('clang'),'-std=c11','-O2','-Wall','-Wextra','-Werror',
            '-DJM_BOARD_V1','-DMOTOR_LOOP_ENABLE_DEV_DRIVER=0','-DMOTOR_OBSERVER_DEG_TO_RAD=0.01745329252f',
            '-I'+str(temp)]
    args += ['-I'+str(root/p) for p in ('User/MotorControl/ControlProcess','User/MotorControl/CascadeControl',
        'User/MotorControl/PidManager','User/AppServices/StateMachine','User/AppServices/FaultManager',
        'User/MotorAlgorithms','User/DataHub','User/Common','User/Config','User/Devices','User/Driver','User/MotorCalibration')]
    exe = temp/'observation.exe'
    args += [str(root/'User/MotorControl/tests/test_current_observation.c'),'-o',str(exe)]
    build = subprocess.run(args,capture_output=True,text=True,encoding='utf-8',errors='replace')
    if build.returncode:
        raise SystemExit(build.stdout+build.stderr)
    subprocess.run([str(exe)],check=True)
