"""Produce the CE layout 3 OTA package and the SWD application seed."""

import argparse
from hashlib import sha256
from pathlib import Path
from struct import pack, unpack_from
from zlib import crc32

from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.asymmetric.utils import decode_dss_signature, encode_dss_signature

APP = 0x08008000
LOG = 0x08078000
PAGE = 2048
MAX_IMAGE = 111 * PAGE
MANIFEST = 144


def pubkey(path):
    key = serialization.load_pem_public_key(path.read_bytes())
    if not isinstance(key, ec.EllipticCurvePublicKey) or not isinstance(key.curve, ec.SECP256R1):
        raise ValueError("ECDSA P-256 public key required")
    return key


def version(label):
    if "." not in label:
        return int(label, 0)
    fields = [int(part) for part in label.split(".")]
    if not 1 <= len(fields) <= 4 or not all(0 <= part <= 255 for part in fields):
        raise argparse.ArgumentTypeError("version must have up to four 8-bit parts")
    return int.from_bytes(bytes(fields).ljust(4, b"\0"), "big")


def integer(text):
    return int(text, 0)


def application_image(data):
    if not 8 <= len(data) <= MAX_IMAGE:
        raise ValueError("application BIN exceeds the layout 3 window or lacks vectors")
    sp, reset = unpack_from("<II", data)
    if sp % 8 or not 0x20000000 < sp <= 0x20017F80 or not reset & 1 or not APP + 8 <= reset < APP + len(data):
        raise ValueError("application must be linked for 0x08008000 with its stack below the OTA mailbox")
    return data.ljust((len(data) + PAGE - 1) // PAGE * PAGE, b"\xff")


def package(args):
    image = application_image(args.input.read_bytes())
    key = serialization.load_pem_private_key(args.key.read_bytes(), password=None)
    if not isinstance(key, ec.EllipticCurvePrivateKey) or not isinstance(key.curve, ec.SECP256R1):
        raise ValueError("ECDSA P-256 private key required")
    if not 1 <= args.sequence <= 0xffffffff or args.hw_min > args.hw_max:
        raise ValueError("invalid release sequence or hardware range")
    head = (
        pack("<4sBBBB5IHBB4I", b"JMOT", 1, MANIFEST, args.board, 3,
             args.hw_min, args.hw_max, args.min_boot, args.version, args.sequence,
             args.schema, 0, 0, APP, len(image), 0, 0)
        + sha256(image).digest()
    )
    r, s = decode_dss_signature(key.sign(head, ec.ECDSA(hashes.SHA256())))
    args.output.write_bytes(head + r.to_bytes(32, "big") + s.to_bytes(32, "big") + image)


def checked_package(path, key):
    data = path.read_bytes()
    manifest, image = data[:MANIFEST], data[MANIFEST:]
    if (len(manifest) != MANIFEST or manifest[:6] != b"JMOT\x01\x90"
            or manifest[6] not in (1, 2) or manifest[7] != 3
            or unpack_from("<4I", manifest, 32) != (APP, len(image), 0, 0)
            or application_image(image) != image
            or sha256(image).digest() != manifest[48:80]):
        raise ValueError("invalid layout 3 package")
    r = int.from_bytes(manifest[80:112], "big")
    s = int.from_bytes(manifest[112:144], "big")
    key.verify(encode_dss_signature(r, s), manifest[:80], ec.ECDSA(hashes.SHA256()))
    return manifest, image


def hex_line(address, record_type, data):
    raw = pack(">BHB", len(data), address, record_type) + data
    return ":" + (raw + bytes([-sum(raw) & 0xff])).hex().upper()


def factory(args):
    manifest, image = checked_package(args.input, pubkey(args.key))
    progress = pack("<IIIHBBBB6x", 1, 0, 0, 0, 1, 0, args.node, 0)
    header = pack("<2I", 0x334C4D4A, 1) + progress + manifest + bytes(MANIFEST)
    seal = 0x314B4F4A
    snapshot = header + pack("<4I", crc32(header), 0, seal, seal ^ 0xffffffff)

    lines = []
    high = None
    for start, content in ((APP, image), (LOG, snapshot)):
        for offset in range(0, len(content), 16):
            address = start + offset
            if high != address >> 16:
                high = address >> 16
                lines.append(hex_line(0, 4, pack(">H", high)))
            lines.append(hex_line(address & 0xffff, 0, content[offset:offset + 16]))
    lines.append(hex_line(0, 1, b""))
    args.output.write_text("\n".join(lines) + "\n", encoding="ascii")


def public_header(args):
    point = pubkey(args.input).public_numbers()
    raw = point.x.to_bytes(32, "big") + point.y.to_bytes(32, "big")
    key_bytes = ", ".join(f"0x{value:02x}" for value in raw)
    args.output.write_text(
        f"#include <stdint.h>\nstatic const uint8_t jm_ota_public_key[64] = {{{key_bytes}}};\n",
        encoding="ascii",
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    for command, handler in (("pack", package), ("factory", factory), ("public-header", public_header)):
        subparser = sub.add_parser(command)
        subparser.add_argument("input", type=Path)
        subparser.add_argument("output", type=Path)
        subparser.set_defaults(handler=handler)
        if command in ("pack", "factory"):
            subparser.add_argument("--key", required=True, type=Path)
        if command == "pack":
            subparser.add_argument("--board", type=int, choices=(1, 2), required=True)
            subparser.add_argument("--sequence", type=integer, required=True)
            subparser.add_argument("--version", type=version, required=True)
            subparser.add_argument("--hw-min", type=version, default=0x01000000)
            subparser.add_argument("--hw-max", type=version, default=0x01000000)
            subparser.add_argument("--min-boot", type=version, default=0x00010000)
            subparser.add_argument("--schema", type=integer, default=6)
        if command == "factory":
            subparser.add_argument("--node", type=int, choices=range(1, 128), required=True)
    args = parser.parse_args()
    try:
        args.handler(args)
    except (ValueError, OSError) as exc:
        parser.exit(2, f"{exc}\n")


if __name__ == "__main__":
    main()
