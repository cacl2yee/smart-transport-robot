"""Compile-time configuration regression checks; no robot connection is used.

Run with Python. Uses the existing PlatformIO ARM C++ compiler by default;
ARM_TEST_CXX can select another ARM compiler executable.
"""

import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
HEADER = ROOT / "include" / "ArmActionConfig.h"
DEFAULT_COMPILER = (
    Path.home() / ".platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-g++.exe"
)
CXX = Path(os.environ.get("ARM_TEST_CXX", str(DEFAULT_COMPILER)))


def change_group(header, group, before, after):
    start = header.index("namespace " + group + "\n{")
    end = header.index("} // namespace " + group, start)
    body = header[start:end]
    if body.count(before) != 1:
        raise AssertionError(f"Expected one setting in {group}: {before}")
    return header[:start] + body.replace(before, after) + header[end:]


class ArmActionParametersTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not CXX.is_file():
            raise RuntimeError("ARM C++ compiler not found; set ARM_TEST_CXX")
        cls.header = HEADER.read_text(encoding="utf-8")

    def compile_contract(self, assertions, header=None, assembly=False, body=""):
        with tempfile.TemporaryDirectory(prefix="arm-action-contract-") as folder:
            folder = Path(folder)
            # Legacy MaixCam declares this macro before ArmConfig is included.
            (folder / "Arduino.h").write_text(
                "#include <cstdint>\n#define TIMEOUT_MS 10\n", encoding="utf-8"
            )
            (folder / "ArmActionConfig.h").write_text(
                self.header if header is None else header, encoding="utf-8"
            )
            source = '#include "ArmActionConfig.h"\nusing namespace ArmActionConfig;\n'
            source += "\n".join(
                f'static_assert({value}, "configuration contract {index}");'
                for index, value in enumerate(assertions)
            )
            source += "\n" + body + "\n"
            (folder / "contract.cpp").write_text(source, encoding="utf-8")
            output = folder / ("contract.s" if assembly else "contract.o")
            result = subprocess.run(
                [str(CXX), "-std=gnu++17", "-O2", "-mcpu=cortex-m7", "-mthumb",
                 "-fno-exceptions", "-fno-rtti", "-I", str(folder),
                 "-S" if assembly else "-c", str(folder / "contract.cpp"),
                 "-o", str(output)],
                capture_output=True, text=True, encoding="utf-8", errors="replace",
            )
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            return output.read_text(encoding="utf-8") if assembly else None

    def test_existing_action_defaults_are_preserved(self):
        self.compile_contract([
            "RawPick::M7_SCAN_POSITION_TENTH_MM == 0.0f",
            "RawPick::M7_PICK_POSITION_TENTH_MM == 650.0f",
            "RawPick::M7_PICK_VELOCITY == 34464",
            "RawPick::M6_ACCELERATION == 44",
            "StoragePick::M7_POSITION_TENTH_MM == 345.0f",
            "RawToStorage::M7_POSITION_TENTH_MM == 345.0f",
            "GroundToStorage::M7_POSITION_TENTH_MM == 345.0f",
            "GroundPick::M7_POSITION_TENTH_MM == 1400.0f",
            "GroundPlace::PROFILE.position == 1400.0f",
            "TemporaryPlace::PROFILE.position == 1400.0f",
            "TemporaryScan::M7_POSITION_TENTH_MM == 1100.0f",
            "TemporaryStack::PROFILE.position == 750.0f",
            "RawToStorage::GRIPPER_RELEASE_ANGLE_DEG == -50",
            "GroundToStorage::GRIPPER_RELEASE_ANGLE_DEG == -42",
            "StoragePlaceTest::GRIPPER_RELEASE_ANGLE_DEG == -50",
            "GroundPlace::PROFILE.releaseTimeMs == 300",
            "GroundPlace::PROFILE.releasePowerMw == 0",
        ])

    def test_storage_pick_height_does_not_change_either_storage_place(self):
        header = change_group(self.header, "StoragePick",
                              "M7_POSITION_TENTH_MM = 345.0f", "M7_POSITION_TENTH_MM = 320.0f")
        self.compile_contract([
            "StoragePick::M7_POSITION_TENTH_MM == 320.0f",
            "RawToStorage::M7_POSITION_TENTH_MM == 345.0f",
            "GroundToStorage::M7_POSITION_TENTH_MM == 345.0f",
            "StoragePlaceTest::M7_POSITION_TENTH_MM == 345.0f",
        ], header)

    def test_ground_place_depth_does_not_change_pick_or_scan_or_stacking(self):
        header = change_group(self.header, "GroundPlace",
                              "M7_POSITION_TENTH_MM = 1400.0f", "M7_POSITION_TENTH_MM = 1500.0f")
        self.compile_contract([
            "GroundPlace::PROFILE.position == 1500.0f",
            "GroundPick::M7_POSITION_TENTH_MM == 1400.0f",
            "DigitScan::M7_POSITION_TENTH_MM == 1300.0f",
            "TemporaryPlace::PROFILE.position == 1400.0f",
            "TemporaryStack::PROFILE.position == 750.0f",
        ], header)

    def test_raw_storage_coordinates_do_not_change_pick_or_ground_return(self):
        header = change_group(self.header, "RawToStorage",
                              "{-1080.0f, -1100.0f, -1090.0f}",
                              "{-1080.0f, -1100.0f, -1000.0f}")
        self.compile_contract([
            "RawToStorage::M5_SLOT_ANGLES_TENTH_DEG[2] == -1000.0f",
            "StoragePick::M5_SLOT_ANGLES_TENTH_DEG[2] == -1090.0f",
            "GroundToStorage::M5_SLOT_ANGLES_TENTH_DEG[2] == -1090.0f",
        ], header)

    def test_stacking_profile_uses_its_own_speed_and_release(self):
        header = change_group(self.header, "TemporaryStack",
                              "M7_DOWN_VELOCITY = 5000", "M7_DOWN_VELOCITY = 4500")
        header = change_group(header, "TemporaryStack",
                              "GRIPPER_RELEASE_ANGLE_DEG = -80", "GRIPPER_RELEASE_ANGLE_DEG = -75")
        self.compile_contract([
            "TemporaryStack::PROFILE.velocity == 4500",
            "TemporaryStack::PROFILE.releaseAngle == -75",
            "GroundPlace::PROFILE.velocity == 5000",
            "GroundPlace::PROFILE.releaseAngle == -80",
            "TemporaryPlace::PROFILE.velocity == 5000",
        ], header)

    def test_raw_m6_retraction_is_independent(self):
        header = self.header
        group = header.split("namespace RawToStorage\n{", 1)[1].split("} // namespace RawToStorage", 1)[0]
        for name, value in (("M6_RETRACT_VELOCITY", "9000"),
                            ("M6_RETRACT_ACCELERATION", "120"), ("M6_RETRACT_SETTLE_MS", "250")):
            previous = re.search(r"\b" + name + r"\s*=\s*([^;]+)", group).group(1)
            header = change_group(header, "RawToStorage", name + " = " + previous, name + " = " + value)
        self.compile_contract([
            "RawToStorage::M6_RETRACT_VELOCITY == 9000",
            "RawToStorage::M6_RETRACT_ACCELERATION == 120",
            "RawToStorage::M6_RETRACT_SETTLE_MS == 250",
            "RawToStorage::MOTION.m6Velocity == RawToStorage::M6_VELOCITY",
            "RawToStorage::MOTION.m6Acceleration == RawToStorage::M6_ACCELERATION",
            "RawToStorage::MOTION.m6SettleMs == RawToStorage::M6_SETTLE_MS",
            "RawPick::MOTION.m6Velocity == RawPick::M6_VELOCITY",
            "StoragePick::MOTION.m6Velocity == StoragePick::M6_VELOCITY",
        ], header)

    def test_nested_motion_scope_restores_profile_and_time_coefficient(self):
        # The optimizer evaluates this pure contract. Requiring a constant zero
        # result checks nested scopes and early return without running ARM code.
        assembly = self.compile_contract([], assembly=True, body=r'''
static bool enter_and_return(const Motion *&active, float &coefficient)
{
    MotionScope inner(active, coefficient, GroundToStorage::MOTION);
    return active == &GroundToStorage::MOTION &&
           coefficient == GroundToStorage::TIME_COEFFICIENT;
}
extern "C" int motion_scope_contract()
{
    const Motion *active = &Reset::MOTION;
    float coefficient = 1.25f;
    {
        MotionScope outer(active, coefficient, RawPick::MOTION);
        if (active != &RawPick::MOTION || coefficient != RawPick::TIME_COEFFICIENT)
            return 1;
        if (!enter_and_return(active, coefficient))
            return 2;
        if (active != &RawPick::MOTION || coefficient != RawPick::TIME_COEFFICIENT)
            return 3;
    }
    return active == &Reset::MOTION && coefficient == 1.25f ? 0 : 4;
}
''')
        function = assembly.split("motion_scope_contract:\n", 1)[1].split(".size", 1)[0]
        instructions = re.findall(r"^\s+([a-z][a-z0-9.]*)\s+([^\n]+)", function, re.M)
        self.assertEqual(len(instructions), 2, function)
        self.assertRegex(" ".join(instructions[0]), r"movs? r0,\s*#0$")
        self.assertRegex(" ".join(instructions[1]), r"bx lr$")


if __name__ == "__main__":
    unittest.main(verbosity=2)
