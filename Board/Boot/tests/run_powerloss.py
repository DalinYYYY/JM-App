"""Run the bootloader CAN and flash fault-injection checks against a CE APP BIN."""

import argparse
import os
from pathlib import Path
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory

from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import ec

BOOT = Path(__file__).resolve().parents[1]
USER = BOOT.parents[1] / "User"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bin", type=Path)
    parser.add_argument("--cc", default="clang")
    args = parser.parse_args()

    with TemporaryDirectory(prefix="jointmotor-ota-") as temp:
        work = Path(temp)
        key = ec.generate_private_key(ec.SECP256R1())
        secret = work / "dev.pem"
        public = work / "dev.pub.pem"
        secret.write_bytes(key.private_bytes(
            serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
            serialization.NoEncryption(),
        ))
        public.write_bytes(key.public_key().public_bytes(
            serialization.Encoding.PEM, serialization.PublicFormat.SubjectPublicKeyInfo,
        ))

        def pack(*options):
            subprocess.run([sys.executable, BOOT / "ota_pack.py", *options], check=True)

        old_bin = work / "old.bin"
        old_bin.write_bytes(struct.pack("<III", 0x20017F80, 0x08008009, 0xE7FEE7FE))
        old_pkg = work / "old.jmota"
        new_pkg = work / "new.jmota"
        for seq, app, package in ((1, old_bin, old_pkg), (2, args.bin, new_pkg)):
            pack("pack", app, package, "--key", secret, "--board", "2",
                 "--version", f"0.1.2.{seq}", "--sequence", str(seq))
        factory_hex = work / "factory.hex"
        pack("factory", old_pkg, factory_hex, "--key", public, "--node", "7")
        pack("public-header", public, work / "ota_public_key.h")

        seed = work / "seed.bin"
        high = 0
        log = bytearray()
        for line in factory_hex.read_text().splitlines():
            record = bytes.fromhex(line[1:])
            assert sum(record) & 0xff == 0
            if record[3] == 4:
                high = int.from_bytes(record[4:6], "big") << 16
            if record[3] == 0:
                address = high | int.from_bytes(record[1:3], "big")
                if 0x08078000 <= address < 0x08078800:
                    assert address == 0x08078000 + len(log)
                    log.extend(record[4:-1])
                else:
                    assert 0x08008000 <= address < 0x0803F800
        seed.write_bytes(log)

        vendor = BOOT / "vendor/micro-ecc"
        exe = work / ("ota_powerloss.exe" if os.name == "nt" else "ota_powerloss")
        definitions = [
            "-DuECC_PLATFORM=uECC_arch_other", "-DuECC_WORD_SIZE=4",
            "-DuECC_SUPPORTS_secp160r1=0", "-DuECC_SUPPORTS_secp192r1=0",
            "-DuECC_SUPPORTS_secp224r1=0", "-DuECC_SUPPORTS_secp256k1=0",
            "-DuECC_SUPPORT_COMPRESSED_POINT=0", "-DuECC_OPTIMIZATION_LEVEL=2",
        ]
        subprocess.run([
            args.cc, "-std=c11", "-O2", *definitions, "-I", BOOT, "-I", work,
            "-I", vendor, "-I", USER / "Common", "-I", USER / "Protocol/joint_proto",
            BOOT / "tests/ota_powerloss.c", BOOT / "ota_core.c", BOOT / "ota_crypto.c",
            BOOT / "ota_journal.c", BOOT / "ota_can.c", USER / "Common/crc16.c",
            vendor / "uECC.c", "-o", exe,
            *(["-D_CRT_SECURE_NO_WARNINGS", "-ladvapi32"] if os.name == "nt" else []),
        ], check=True)
        subprocess.run([exe, old_pkg, new_pkg, seed], check=True)


if __name__ == "__main__":
    main()
