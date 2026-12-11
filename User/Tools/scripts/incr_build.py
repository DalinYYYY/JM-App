"""Keil 和 EIDE OTA 编译前递增 APP 版本。

由 uvprojx 的 Before Build/Rebuild 用户命令调用, 每次 Build/Rebuild 前
将 User/DataHub/version.h 的 APP_VERSION_BUILD 加一，每个字段占 8 位。

按字节读写与正则替换, 不改变文件编码与其余内容。
用法: python incr_build.py [version.h路径]  (缺省按脚本位置推导)
"""
import re
import sys
from pathlib import Path

# User\Tools\scripts\incr_build.py -> parents[2] = User -> User\DataHub\version.h
DEFAULT_PATH = Path(__file__).resolve().parents[2] / "DataHub" / "version.h"


def main() -> int:
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_PATH
    try:
        data = path.read_bytes()
    except OSError as e:
        print(f"incr_build: 读取失败 {path}: {e}")
        return 1
    fields = (b"MAJOR", b"MINOR", b"PATCH", b"BUILD")
    matches = [re.search(rb"(?m)^#define[ \t]+APP_VERSION_" + field + rb"[ \t]+(\d+)", data)
               for field in fields]
    if any(match is None for match in matches):
        print(f"incr_build: APP_VERSION 字段不完整 ({path})")
        return 1
    old = tuple(int(match.group(1)) for match in matches)
    if any(part > 255 for part in old) or old == (255, 255, 255, 255):
        print(f"incr_build: APP_VERSION 超出 32 位范围 ({path})")
        return 1
    new = tuple((int.from_bytes(bytes(old), "big") + 1).to_bytes(4, "big"))
    updates = [(match, after) for match, before, after in zip(matches, old, new) if before != after]
    for match, part in sorted(updates, key=lambda item: item[0].start(1), reverse=True):
        data = data[:match.start(1)] + str(part).encode("ascii") + data[match.end(1):]
    path.write_bytes(data)
    old_text = ".".join(map(str, old))
    new_text = ".".join(map(str, new))
    print(f"incr_build: APP_VERSION {old_text} -> {new_text}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
