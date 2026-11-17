"""Check memory, display and neighbor positioning contracts without robot hardware."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
CXX = Path(os.environ.get("ARM_TEST_CXX", str(
    Path.home() / ".platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-g++.exe"
)))


class RawMaterialMemoryTest(unittest.TestCase):
    def compile_contract(self, source, includes=()):
        self.assertTrue(CXX.is_file(), "ARM compiler missing; set ARM_TEST_CXX")
        with tempfile.TemporaryDirectory(prefix="raw-material-memory-") as folder:
            run = subprocess.run([
                str(CXX), "-std=gnu++17", "-O2", "-mcpu=cortex-m7", "-mthumb",
                "-fno-exceptions", "-fno-rtti", *[arg for p in includes for arg in ("-I", str(p))],
                "-I", str(ROOT / "lib/RawMaterialMemory"), "-I", str(ROOT / "include"), "-c", str(source),
                "-o", str(Path(folder) / "contracts.o"),
            ], capture_output=True, text=True, encoding="utf-8", errors="replace")
            self.assertEqual(run.returncode, 0, run.stdout + run.stderr)

    def test_memory_and_qr_display(self):
        self.compile_contract(ROOT / "tests/raw_material_memory_contract.cpp")

    def test_neighbor_coordinates_and_recognition(self):
        self.compile_contract(ROOT / "tests/raw_material_position_contract.cpp")

    def test_previous_and_next_parameters_are_independent(self):
        with tempfile.TemporaryDirectory(prefix="raw-position-config-") as folder:
            folder = Path(folder)
            config = (ROOT / "include/RawMaterialPositionConfig.h").read_text(encoding="utf-8")
            config = config.replace("M5_ADD_TENTH_DEG = 0.0f", "M5_ADD_TENTH_DEG = 123.0f", 1)
            config = config.replace("VISION_X_GAIN = 1.0f", "VISION_X_GAIN = 5.0f", 1)
            (folder / "RawMaterialPositionConfig.h").write_text(config, encoding="utf-8")
            contract = folder / "independence.cpp"
            contract.write_text('''#include "RawMaterialPositioning.h"
namespace P = RawMaterialPositionConfig;
static_assert(P::Previous::SETTINGS.m5OffsetTenthDeg == 123);
static_assert(P::Previous::SETTINGS.vision.xGain == 5);
static_assert(P::Next::SETTINGS.m5OffsetTenthDeg == 0);
static_assert(P::Next::SETTINGS.vision.xGain == 1);
''', encoding="utf-8")
            self.compile_contract(contract, (folder,))


if __name__ == "__main__":
    unittest.main(verbosity=2)
