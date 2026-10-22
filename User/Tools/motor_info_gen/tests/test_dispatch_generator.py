"""Compile generated dispatchers and exercise schema changes without changing CSV."""
import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

GENERATOR = Path(__file__).resolve().parents[1] / "motor_info_generate.py"
spec = importlib.util.spec_from_file_location("motor_info_generator", GENERATOR)
generator = importlib.util.module_from_spec(spec)
spec.loader.exec_module(generator)


def parameter(pid, name, dtype, minimum, maximum, access="RW"):
    return dict(Index=pid, VariableName=name, DataType=dtype, Min=minimum, Max=maximum,
                Access=access, Category="SystemParam")


class DispatchGeneratorTests(unittest.TestCase):
    def test_accumulated_zero_float32_range(self):
        maximum = '3.4028234663852886e38'
        self.assertEqual(generator.format_float(maximum), maximum + 'f')
        self.compile_and_run([parameter(48, 'device_zero', 'float', '-' + maximum, maximum)], """
    float value = 1257.25f;
    uint32_t bits; memcpy(&bits, &value, 4);
    write_check(48, bits, 4, 0);
    read_check(48, 6, 4, bits);
    value = -1257.25f; memcpy(&bits, &value, 4);
    write_check(48, bits, 4, 0);
    value = NAN; memcpy(&bits, &value, 4); write_check(48, bits, 4, -2);
    value = INFINITY; memcpy(&bits, &value, 4); write_check(48, bits, 4, -2);
    value = -INFINITY; memcpy(&bits, &value, 4); write_check(48, bits, 4, -2);
""")

    def compile_and_run(self, params, checks):
        compiler = os.environ.get("CLANG") or shutil.which("clang")
        if not compiler:
            self.skipTest("clang is required for generated C behavior checks")
        with tempfile.TemporaryDirectory(prefix="motor-info-generator-") as temporary:
            out = Path(temporary)
            fields = "\n".join(f"{p['DataType']} {p['VariableName']};" for p in params)
            header = """#include <stdint.h>
#define MOTOR_INFO_TYPE_U8 0
#define MOTOR_INFO_TYPE_I8 1
#define MOTOR_INFO_TYPE_U16 2
#define MOTOR_INFO_TYPE_I16 3
#define MOTOR_INFO_TYPE_U32 4
#define MOTOR_INFO_TYPE_I32 5
#define MOTOR_INFO_TYPE_F32 6
#define MOTOR_INFO_TYPE_U64 8
""" + f"#define MOTOR_INFO_PARAM_COUNT {len(params)}\n#define MOTOR_INFO_MAX_PID {max(p['Index'] for p in params)}\n"
            header += "typedef union { uint8_t raw[1024]; struct { struct {\n" + fields + "\n} system; } blocks; } motor_info_t;\n"
            (out / "motor_info.h").write_text(header, encoding="utf-8")
            support = """#include "motor_info.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <string.h>
"""
            dispatch = "\n".join(generator.build_dispatch_c_lines(params, "motor_info", "motor_info_t"))
            fixture = """
static motor_info_t cfg;
static void write_check(uint16_t pid, uint64_t bits, uint8_t len, int expected) {
    motor_info_t before = cfg;
    uint8_t raw[8]; memcpy(raw, &bits, 8);
    assert(motor_info_check_write(pid, raw, len) == expected);
    assert(motor_info_dispatch_write(pid, &cfg, raw, len) == expected);
    if (expected != 0) assert(memcmp(&before, &cfg, sizeof(cfg)) == 0);
}
static void read_check(uint16_t pid, uint8_t type, uint8_t size, uint64_t expected) {
    uint8_t raw[8], actual_type = 255, len = 255, reported_size = 255;
    memset(raw, 0xa5, sizeof(raw));
    assert(motor_info_dispatch_read(pid, &cfg, raw, &actual_type, &len) == 0);
    assert(motor_info_param_size(pid, &reported_size) == 0);
    assert(actual_type == type && len == size && reported_size == size);
    uint64_t actual; memcpy(&actual, raw, 8); assert(actual == expected);
}
int main(void) {
    assert(sizeof(cfg) == 1024);
""" + checks + "\nreturn 0;\n}\n"
            c = out / "dispatch_test.c"
            c.write_text(support + dispatch + fixture, encoding="utf-8")
            exe = out / ("dispatch_test.exe" if os.name == "nt" else "dispatch_test")
            result = subprocess.run([compiler, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                                     str(c), "-o", str(exe)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            result = subprocess.run([str(exe)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_mixed_widths_u64_permissions_and_optional_ranges(self):
        params = [parameter(0, "counter", "uint32_t", "0", "4294967295", "RO"),
                  parameter(3, "u8", "uint8_t", "2", "7"),
                  parameter(7, "i8", "int8_t", "-5", "3"),
                  parameter(16, "u16", "uint16_t", "3", "5000"),
                  parameter(17, "i16", "int16_t", "-200", "200"),
                  parameter(31, "u32", "uint32_t", "1", "4000000000"),
                  parameter(64, "i32", "int32_t", "-100000", "100000"),
                  parameter(65, "f32", "float", "0.1", "3.3"),
                  parameter(127, "unranged", "uint32_t", "0", "0"),
                  parameter(191, "u64", "uint64_t", "5", "18446744073709551614")]
        self.compile_and_run(params, """
    write_check(0, 1, 4, -3);
    write_check(3, 2, 1, 0); read_check(3, 0, 1, 2);
    write_check(3, 1, 1, -2); write_check(3, 8, 1, -2); write_check(3, 2, 0, -2);
    write_check(7, (uint8_t)-5, 1, 0); read_check(7, 1, 1, (uint8_t)-5);
    write_check(7, (uint8_t)-6, 1, -2);
    write_check(16, 5000, 2, 0); read_check(16, 2, 2, 5000);
    write_check(16, 5001, 2, -2);
    write_check(17, (uint16_t)-200, 2, 0); read_check(17, 3, 2, (uint16_t)-200);
    write_check(17, 201, 2, -2);
    write_check(31, 4000000000U, 4, 0); read_check(31, 4, 4, 4000000000U);
    write_check(31, UINT32_MAX, 4, -2);
    write_check(64, (uint32_t)-100000, 4, 0); read_check(64, 5, 4, (uint32_t)-100000);
    write_check(64, 100001, 4, -2);
    write_check(65, 0x3f800000, 4, 0); read_check(65, 6, 4, 0x3f800000);
    write_check(65, 0x7fc00000, 4, -2); write_check(65, 0x7f800000, 4, -2);
    write_check(127, UINT32_MAX, 4, 0); read_check(127, 4, 4, UINT32_MAX);
    write_check(191, 0x100000001ULL, 8, 0); read_check(191, 8, 8, 0x100000001ULL);
    write_check(191, UINT64_MAX - 1, 8, 0); read_check(191, 8, 8, UINT64_MAX - 1);
    uint64_t wide = 0; assert(motor_info_read_u64(&cfg, 191, &wide) == 0 && wide == UINT64_MAX - 1);
    write_check(191, UINT64_MAX, 8, -2); write_check(191, 4, 8, -2); write_check(191, 5, 7, -2);
    write_check(2, 0, 8, -1); write_check(65535, 0, 8, -1);
    assert(motor_info_check_write(3, NULL, 1) == -1);
""")

    def test_uniform_byte_schema(self):
        self.compile_and_run([parameter(0, "byte", "uint8_t", "1", "4"),
                              parameter(7, "readonly_byte", "uint8_t", "0", "255", "RO")], """
    write_check(0, 4, 1, 0); read_check(0, 0, 1, 4);
    write_check(0, 5, 1, -2); write_check(0, 1, 0, -2);
    write_check(7, 1, 1, -3); write_check(1, 0, 1, -1);
""")

    def test_uniform_u64_schema(self):
        self.compile_and_run([parameter(0, "wide", "uint64_t", "1", "18446744073709551615"),
                              parameter(7, "readonly_wide", "uint64_t", "0", "18446744073709551615", "RO")], """
    write_check(0, UINT64_MAX, 8, 0); read_check(0, 8, 8, UINT64_MAX);
    write_check(0, 0, 8, -2); write_check(0, 1, 7, -2);
    write_check(7, 1, 8, -3); write_check(1, 0, 8, -1);
""")


if __name__ == "__main__":
    unittest.main()
