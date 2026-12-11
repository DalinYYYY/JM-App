"""Package the V2 EIDE AC5 OTA target from its linked application."""

import argparse
import os
from pathlib import Path
from struct import Struct
import sys
from tempfile import NamedTemporaryFile

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "Boot"))

from ota_pack import APP, MAX_IMAGE, package


IMAGE_TAG = b"JMCEAPP\x01"
IDENTITY = Struct("<8sIIHBB")
ELF_HEADER = Struct("<16sHHIIIIIHHHHHH")
ELF_SEGMENT = Struct("<8I")


def linked_image(prefix: Path) -> tuple[Path, int, int, int]:
    binary = prefix.with_suffix(".bin")
    image = binary.read_bytes()
    elf = prefix.with_suffix(".axf").read_bytes()

    if len(elf) < ELF_HEADER.size or not elf.startswith(b"\x7fELF\x01\x01\x01"):
        raise ValueError("Expected an ARM ELF32 AXF")
    header = ELF_HEADER.unpack_from(elf)
    if header[2] != 40:
        raise ValueError("The AXF does not target ARM")
    start, size, count = header[5], header[9], header[10]
    if size != ELF_SEGMENT.size or start + size * count > len(elf):
        raise ValueError("Invalid AXF program headers")

    load = [segment for offset in range(start, start + size * count, size)
            if (segment := ELF_SEGMENT.unpack_from(elf, offset))[0] == 1 and segment[4]]
    if len(load) != 1:
        raise ValueError("The OTA APP must have one file-backed Flash load region")
    _, offset, _, address, length, *_ = load[0]
    if (address != APP or not 0 < length <= MAX_IMAGE or length != len(image) or
            elf[offset:offset + length] != image):
        raise ValueError("The BIN must match the linked slot A image at 0x08008000")

    marker = image.find(IMAGE_TAG)
    if marker < 0 or marker + IDENTITY.size > len(image) or image.find(IMAGE_TAG, marker + 1) >= 0:
        raise ValueError("Cannot identify the compiled OTA APP")
    _, app, hardware, schema, board, layout = IDENTITY.unpack_from(image, marker)
    if not app or board != 2 or layout != 3:
        raise ValueError("Expected a V2 CE layout 3 OTA application")
    return binary, app, hardware, schema


def bundled_key() -> Path:
    if key := os.environ.get("JM_OTA_SIGNING_KEY"):
        return Path(key)
    local = Path(os.environ.get("LOCALAPPDATA") or Path.home() / "AppData/Local")
    return local / "JointMotor/CE-OTA-Signing/local-release-private.pem"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path, help="EIDE ExecutableName without suffix")
    parser.add_argument("--show", action="store_true", help="print the package to select in JM Studio")
    args = parser.parse_args()

    try:
        binary, version, hardware, schema = linked_image(args.executable.resolve())
        version_text = ".".join(str(byte) for byte in version.to_bytes(4, "big"))
        target = binary.with_name(f"JointMotor_CE_V2_AC5_{version_text}.jmota")
        if not args.show:
            key = bundled_key()
            if not key.is_file():
                raise ValueError("Set JM_OTA_SIGNING_KEY to a P-256 key trusted by the CE Bootloader")

            with NamedTemporaryFile(dir=target.parent, suffix=".jmota.tmp", delete=False) as stream:
                temporary = Path(stream.name)
            try:
                package(argparse.Namespace(input=binary, output=temporary, key=key, board=2,
                                           sequence=version, version=version, hw_min=hardware,
                                           hw_max=hardware, min_boot=0x00010000, schema=schema))
                temporary.replace(target)
            finally:
                temporary.unlink(missing_ok=True)
        if not target.is_file():
            raise ValueError("Build the V2_AC5_OTA target first")
    except (OSError, ValueError) as exc:
        parser.exit(2, f"EIDE OTA: {exc}\n")

    if not args.show:
        print(f"OTA APP {version_text}, release sequence {version}, {binary.stat().st_size} bytes")
    print(f"JM Studio CAN firmware package: {target}")


if __name__ == "__main__":
    main()
