"""Build the production MT6835 driver and adapter with mocked SPI/GPIO."""
from pathlib import Path
import os
import shutil
import subprocess
import sys

root = Path(__file__).resolve().parents[3]
tests = Path(__file__).resolve().parent
out = root / ".plan/mt6835_direction_20261014/host"
out.mkdir(parents=True, exist_ok=True)
compiler = os.environ.get("CLANG") or shutil.which("clang")
if not compiler:
    raise SystemExit("Set CLANG or install clang to run the host regression.")
exe = out / ("test_mt6835_direction.exe" if os.name == "nt" else "test_mt6835_direction")
args = [compiler, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
        "-Wno-unused-function", "-D_CRT_SECURE_NO_WARNINGS",
        "-include", str(tests / "mt6835_host_stubs.h")]
args += ["-I" + str(root / item) for item in (
    "User/Devices", "User/Driver", "User/Config", "User/Common")]
args += [str(root / "User/Devices" / item) for item in (
    "dev_mt6835.c", "dev_encoder_mt6835.c")]
args += [str(tests / "test_mt6835_direction.c"), "-o", str(exe)]
if os.name != "nt":
    args.append("-lm")
build = subprocess.run(args, cwd=root, capture_output=True, text=True, encoding="utf-8", errors="replace")
(out / "compile.log").write_text(build.stdout + build.stderr, encoding="utf-8")
if build.returncode:
    print(build.stdout + build.stderr, end="")
    raise SystemExit(build.returncode)
result = subprocess.run([str(exe)], cwd=root, capture_output=True, text=True, encoding="utf-8", errors="replace")
(out / "test_results.txt").write_text(result.stdout + result.stderr, encoding="utf-8")
print(result.stdout + result.stderr, end="")
sys.exit(result.returncode)
