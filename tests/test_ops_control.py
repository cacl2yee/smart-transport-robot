"""Compile production OPS core contracts without connecting or driving hardware."""
import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
CXX = Path(os.environ.get("ARM_TEST_CXX", str(
    Path.home() / ".platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-g++.exe"
)))


class OpsControlTest(unittest.TestCase):
    def test_packet_transform_controller_and_watchdogs(self):
        self.assertTrue(CXX.is_file(), "ARM compiler missing; set ARM_TEST_CXX")
        with tempfile.TemporaryDirectory(prefix="ops-control-") as folder:
            output = Path(folder) / "contracts.s"
            run = subprocess.run([
                str(CXX), "-std=gnu++17", "-O3", "-funroll-loops", "-fconstexpr-ops-limit=200000000",
                "-mcpu=cortex-m7", "-mthumb",
                "-fno-exceptions", "-fno-rtti", "-I", str(ROOT / "lib/OpsChassisTestRuntime"),
                "-I", str(ROOT / "include"),
                "-S", str(ROOT / "tests/ops_control_contract.cpp"), "-o", str(output),
            ], capture_output=True, text=True, encoding="utf-8", errors="replace")
            self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
            assembly = output.read_text(encoding="utf-8")
            function = assembly.split("ops_decode_contract:\n", 1)[1].split(".size", 1)[0]
            instructions = re.findall(r"^\s+([a-z][a-z0-9.]*)\s+([^\n]+)", function, re.M)
            self.assertEqual(len(instructions), 2, function)
            self.assertRegex(" ".join(instructions[0]), r"movs? r0,\s*#0$")
            self.assertRegex(" ".join(instructions[1]), r"bx lr$")


if __name__ == "__main__":
    unittest.main(verbosity=2)
