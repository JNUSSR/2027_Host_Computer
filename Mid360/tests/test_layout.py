import importlib.util
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace
import unittest
import xml.etree.ElementTree as ET


PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "scripts"))
from algorithm_catalog import ALGORITHMS, PROJECT as CATALOG_PROJECT, select_algorithms
from check_workspace import verify_prefix


class LayoutTests(unittest.TestCase):
    def test_unique_packages(self):
        packages = {}
        for path in PROJECT.rglob("package.xml"):
            name = ET.parse(path).findtext("name")
            self.assertNotIn(name, packages, f"duplicate {name}: {path}")
            packages[name] = path
        for name, algorithm in ALGORITHMS.items():
            self.assertEqual(packages[name].parent, algorithm.source)
            self.assertTrue((algorithm.source / "config" / algorithm.config).is_file())
        self.assertEqual(CATALOG_PROJECT, PROJECT)
        for old in ("fast_lio_comparison", "fast_livo2_ros2_src", "Livox-SDK2"):
            self.assertFalse((PROJECT / old).exists())

    def test_selectors_and_legacy_aliases(self):
        self.assertEqual(select_algorithms("both"), ["fast_lio", "fast_livo2"])
        self.assertEqual(select_algorithms("lio"), ["fast_lio"])
        self.assertEqual(select_algorithms("fastlio"), ["fast_lio"])
        self.assertEqual(select_algorithms("livo2"), ["fast_livo2"])
        self.assertEqual(select_algorithms("fastlivo2"), ["fast_livo2"])
        self.assertEqual(select_algorithms("fast_lio_weighted"), ["fast_lio_weighted"])
        with self.assertRaises(ValueError):
            select_algorithms("unknown")
        self.assertEqual(ALGORITHMS["fast_lio"].topic_name, "fastlio")
        self.assertEqual(ALGORITHMS["fast_livo2"].topic_name, "fastlivo2")

    def test_workspace_prefixes(self):
        workspace = PROJECT.parent / ".workspaces/mid360"
        prefix = workspace / "install/fast_lio"
        self.assertEqual(verify_prefix("fast_lio", prefix, workspace), prefix.resolve())
        self.assertEqual(verify_prefix("fast_lio", workspace / "install", workspace),
                         (workspace / "install").resolve())
        with self.assertRaises(RuntimeError):
            verify_prefix("fast_lio", workspace.parent / "old/install/fast_lio", workspace)
        with self.assertRaises(RuntimeError):
            verify_prefix("fast_lio", workspace / "install_other/fast_lio", workspace)

    def test_split_and_weight_defaults(self):
        baseline = (PROJECT / "algorithms/fast_lio/src/laserMapping.cpp").read_text()
        weighted = (PROJECT / "algorithms/fast_lio_weighted/src/laserMapping.cpp").read_text()
        self.assertNotIn("static_confidence", baseline)
        self.assertNotIn("selected_weights", baseline)
        self.assertIn('declare_parameter<bool>("static_confidence.enabled", true)', weighted)
        self.assertIn("static_reference_valid && static_reference->ready()", weighted)
        self.assertIn("selected_weights[effct_feat_num] = 1.0", weighted)
        self.assertIn("const double scale = std::sqrt(selected_weights[i])", weighted)
        self.assertIn("ekfom_data.h_x.row(i) *= scale", weighted)
        self.assertIn("ekfom_data.h(i) *= scale", weighted)
        for text in (baseline, weighted):
            self.assertIn('get_parameter("fixed_map.input"', text)
            self.assertIn("if (fixed_map_input.empty()) map_incremental()", text)
        header = (PROJECT / "algorithms/fast_lio_weighted/include/common_lib.h").read_text()
        self.assertIn("fast_lio_weighted::msg::Pose6D", header)

    def test_livo_manual_packages_are_separate(self):
        algorithms = PROJECT / "algorithms"
        baseline = (algorithms / "fast_livo2/src/voxel_map.cpp").read_text()
        manual_map = (algorithms / "fast_livo2_manual_map/src/voxel_map.cpp").read_text()
        weighted = (algorithms / "fast_livo2_manual_weighted/src/voxel_map.cpp").read_text()
        self.assertNotIn("observation_writer_", baseline)
        self.assertNotIn("manual_trusted_grid_", baseline)
        self.assertIn("observation_writer_", manual_map)
        self.assertNotIn("manual_trusted_grid_", manual_map)
        self.assertIn("observation_writer_", weighted)
        self.assertIn("manual_trusted_grid_", weighted)

    def test_launches_and_python_syntax(self):
        paths = list((PROJECT / "scripts").glob("*.py"))
        paths += list((PROJECT / "tests").glob("*.py"))
        paths += list((PROJECT / "algorithms").glob("*/launch/*.py"))
        paths += list((PROJECT / "integration").glob("*/launch/*.py"))
        for path in paths:
            compile(path.read_bytes(), str(path), "exec")
        for path in (PROJECT / "scripts").glob("*.sh"):
            subprocess.run(["bash", "-n", str(path)], check=True)

    @unittest.skipUnless(importlib.util.find_spec("rclpy"), "ROS Python environment required")
    def test_live_commands(self):
        from live_coordinates import mapper_command

        for name, algorithm in ALGORITHMS.items():
            command = mapper_command(name)
            self.assertEqual(command[:4], ["ros2", "run", name, algorithm.executable])
            self.assertIn(str(algorithm.source / "config" / algorithm.config), command)
            self.assertTrue(any(f"/mid360_live/{algorithm.topic_name}/odom" in arg
                                for arg in command))
            self.assertNotIn("static_confidence.enabled:=false", command)

    @unittest.skipUnless(importlib.util.find_spec("rclpy"), "ROS Python environment required")
    def test_weighted_stationary_notice(self):
        from live_coordinates import CoordinateDisplay, CoordinateState

        display = SimpleNamespace(
            states={"fast_lio_weighted": CoordinateState()}, inputs={})
        lines = CoordinateDisplay.lines(display, 0.0)
        self.assertTrue(any("继续保持静止至少 5 秒" in line for line in lines))
        self.assertFalse(any("看到“更新中”后开始移动" in line for line in lines))
        display.states = {"fast_lio": CoordinateState()}
        self.assertTrue(any("看到“更新中”后开始移动" in line
                            for line in CoordinateDisplay.lines(display, 0.0)))


if __name__ == "__main__":
    unittest.main()
