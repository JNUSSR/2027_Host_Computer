"""End-to-end tests for observation archive selection and map generation."""

import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
import unittest


PROJECT = Path(__file__).resolve().parents[1]
TOOL = Path(os.environ.get(
    "MANUAL_MAP_TOOL",
    PROJECT.parent / ".workspaces/mid360/install/fast_livo2_manual_map/lib/fast_livo2_manual_map/manual_map_tool",
))
MAPPER = TOOL.with_name("fastlivo_mapping")
CONFIG = PROJECT / "algorithms/fast_livo2_manual_map/config/mid360_recorded.yaml"


def write_archive(path):
    # Two separated planes make the effects of retaining one plane observable.
    points = [(x * 0.04, y * 0.04, z)
              for z in (0.0, 2.0) for x in range(10) for y in range(10)]
    with path.open("wb") as stream:
        stream.write(struct.pack("<QI", 0x3153424F324F564C, 1))
        stream.write(struct.pack("<diidI", 0.5, 2, 50, 0.005, 3))
        stream.write(struct.pack("<qqq", 5, 5, 5))
        for frame_type in (1, 0):
            stream.write(struct.pack("<BI", frame_type, len(points)))
            for point in points:
                stream.write(struct.pack("<fff", *point))
                stream.write(struct.pack("<9d", 0.001, 0, 0, 0, 0.001, 0, 0, 0, 0.001))
        stream.write(struct.pack("<B", 2))


def write_selection(path, points):
    header = (
        "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n"
        "TYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(points)}\nDATA ascii\n"
    )
    path.write_text(header + "".join(f"{x} {y} {z}\n" for x, y, z in points))


@unittest.skipUnless(TOOL.is_file(), "Build fast_livo2_manual_map and source its ROS workspace")
class ManualMapTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.archive = self.root / "observations.bin"
        write_archive(self.archive)

    def tearDown(self):
        self.tmp.cleanup()

    def run_tool(self, *args, ok=True):
        result = subprocess.run([str(TOOL), *map(str, args)], capture_output=True, text=True)
        if ok:
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        else:
            self.assertNotEqual(result.returncode, 0, result.stdout + result.stderr)
        return result

    def test_export_and_rebuild_subset(self):
        full = self.root / "full.pcd"
        subset = self.root / "subset.pcd"
        full_map = self.root / "full.map"
        subset_map = self.root / "subset.map"
        self.run_tool("export", self.archive, full)
        points = [(x * 0.04, y * 0.04, 0.0) for x in range(10) for y in range(10)]
        write_selection(subset, points)
        full_result = self.run_tool("build", self.archive, full, full_map)
        subset_result = self.run_tool("build", self.archive, subset, subset_map)
        self.assertIn("400/400", full_result.stdout)
        self.assertIn("200/400", subset_result.stdout)
        self.assertNotEqual(full_map.read_bytes(), subset_map.read_bytes())
        self.assertGreater(subset_map.stat().st_size, 0)

    def test_rejects_truncated_mismatched_and_existing_files(self):
        broken = self.root / "broken.bin"
        broken.write_bytes(self.archive.read_bytes()[:-5])
        self.run_tool("export", broken, self.root / "broken.pcd", ok=False)
        selected = self.root / "other.pcd"
        write_selection(selected, [(100 + x * 0.04, y * 0.04, 0.0)
                                   for x in range(10) for y in range(10)])
        output = self.root / "invalid.map"
        self.run_tool("build", self.archive, selected, output, ok=False)
        self.assertFalse(output.exists())
        existing = self.root / "existing.pcd"
        existing.write_text("untouched")
        self.run_tool("export", self.archive, existing, ok=False)
        self.assertEqual(existing.read_text(), "untouched")

    def test_recording_rejects_existing_or_shared_map_output(self):
        if not MAPPER.is_file():
            self.skipTest("Build fast_livo2")
        existing = self.root / "existing.map"
        existing.write_text("untouched")
        for output in (existing, self.root / "new.bin"):
            archive = output if output != existing else self.root / "new.bin"
            environment = dict(os.environ, LIVO_OBSERVATIONS_OUTPUT=str(archive),
                               LIVO_FIXED_MAP_OUTPUT=str(output))
            environment.pop("LIVO_FIXED_MAP_INPUT", None)
            result = subprocess.run(
                [str(MAPPER), "--ros-args", "--params-file", str(CONFIG)],
                env=environment, capture_output=True, text=True, timeout=30,
            )
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("Fixed map output must be a new file", result.stdout + result.stderr)
            self.assertFalse(archive.exists())
        self.assertEqual(existing.read_text(), "untouched")


class ManualTrustTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++"), "C++ compiler required")
    def test_radius_lookup_matches_brute_force(self):
        with tempfile.TemporaryDirectory() as directory:
            executable = Path(directory) / "manual_trust_check"
            subprocess.run([
                "g++", "-std=c++17", "-O2",
                "-I", str(PROJECT / "algorithms/fast_livo2_manual_weighted/include"),
                str(PROJECT / "tests/manual_trust_check.cpp"), "-o", str(executable),
            ], check=True)
            subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    unittest.main()
