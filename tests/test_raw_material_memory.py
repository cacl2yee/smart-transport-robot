"""Check memory, display and neighbor positioning contracts without robot hardware."""
import os
import re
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

    def test_dynamic_chassis_assistance(self):
        self.compile_contract(ROOT / "tests/raw_material_chassis_assist_contract.cpp")

    def test_auxiliary_color_tracking_and_capture_commit(self):
        self.compile_contract(ROOT / "tests/raw_material_tracking_contract.cpp")

    def test_previous_and_next_parameters_are_independent(self):
        with tempfile.TemporaryDirectory(prefix="raw-position-config-") as folder:
            folder = Path(folder)
            config = (ROOT / "include/RawMaterialPositionConfig.h").read_text(encoding="utf-8")
            next_config = config.split("namespace Next", 1)[1]
            next_angle = re.search(r"M5_ADD_TENTH_DEG\s*=\s*([^;]+)", next_config).group(1)
            next_gain = re.search(r"VISION_X_GAIN\s*=\s*([^;]+)", next_config).group(1)
            next_frames = re.search(r"LOCK_CONFIRM_FRAMES\s*=\s*([^;]+)", next_config).group(1)
            next_stable_ms = re.search(r"LOCK_STABLE_MS\s*=\s*([^;]+)", next_config).group(1)
            config = re.sub(r"M5_ADD_TENTH_DEG\s*=\s*[^;]+", "M5_ADD_TENTH_DEG = 123.0f", config, count=1)
            config = re.sub(r"VISION_X_GAIN\s*=\s*[^;]+", "VISION_X_GAIN = 5.0f", config, count=1)
            config = re.sub(r"LOCK_CONFIRM_FRAMES\s*=\s*[^;]+", "LOCK_CONFIRM_FRAMES = 7", config, count=1)
            config = re.sub(r"LOCK_STABLE_MS\s*=\s*[^;]+", "LOCK_STABLE_MS = 80", config, count=1)
            (folder / "RawMaterialPositionConfig.h").write_text(config, encoding="utf-8")
            contract = folder / "independence.cpp"
            contract.write_text('''#include "RawMaterialPositioning.h"
namespace P = RawMaterialPositionConfig;
static_assert(P::Previous::SETTINGS.m5OffsetTenthDeg == 123);
static_assert(P::Previous::SETTINGS.vision.xGain == 5);
static_assert(P::Previous::SETTINGS.vision.lockFrames == 7);
static_assert(P::Previous::SETTINGS.vision.lockStableMs == 80);
static_assert(P::Next::SETTINGS.m5OffsetTenthDeg == NEXT_ANGLE);
static_assert(P::Next::SETTINGS.vision.xGain == NEXT_GAIN);
static_assert(P::Next::SETTINGS.vision.lockFrames == NEXT_FRAMES);
static_assert(P::Next::SETTINGS.vision.lockStableMs == NEXT_STABLE_MS);
'''.replace("NEXT_ANGLE", next_angle).replace("NEXT_GAIN", next_gain)
                .replace("NEXT_FRAMES", next_frames).replace("NEXT_STABLE_MS", next_stable_ms), encoding="utf-8")
            self.compile_contract(contract, (folder,))

    def test_m6_compensation_and_interval_are_independent_at_all_sites(self):
        with tempfile.TemporaryDirectory(prefix="raw-site-m6-") as folder:
            folder = Path(folder)
            config = (ROOT / "include/RawMaterialPositionConfig.h").read_text(encoding="utf-8")
            cases = (("Anchor", "P::Anchor::M6_VISION", 3, 123),
                     ("Previous", "P::Previous::SETTINGS.vision.m6", 4, 456),
                     ("Next", "P::Next::SETTINGS.vision.m6", 5, 789))
            assertions = []
            for name, settings, gain, interval in cases:
                start = config.index(f"namespace {name}\n{{")
                end = config.index("\n}", start)
                block = config[start:end]
                block = re.sub(r"M6_VISION_GAIN\s*=\s*[^;]+", f"M6_VISION_GAIN = {gain}.0f", block)
                block = re.sub(r"M6_CORRECTION_INTERVAL_MS\s*=\s*[^;]+",
                               f"M6_CORRECTION_INTERVAL_MS = {interval}", block)
                config = config[:start] + block + config[end:]
                assertions.append(f"static_assert({settings}.gain == {gain});\n"
                                  f"static_assert({settings}.correctionIntervalMs == {interval});\n")
            (folder / "RawMaterialPositionConfig.h").write_text(config, encoding="utf-8")
            contract = folder / "m6_independence.cpp"
            contract.write_text('#include "RawMaterialPositioning.h"\nnamespace P = RawMaterialPositionConfig;\n' +
                                "".join(assertions), encoding="utf-8")
            self.compile_contract(contract, (folder,))


if __name__ == "__main__":
    unittest.main(verbosity=2)
