import base64
import math
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from commands import pipeline_command, bag_player_command, raw_record_command
from configuration import (convert_units, dump_parameter_yaml, get_nested, parse_parameter_yaml,
                           save_yaml_preset, upgrade_mapper_yaml)
from geometry import transform_local_pose, transform_local_trace, format_centimeters, format_degrees
from paths import to_wsl_path
from pcd_preview import load_xyz, make_preview, _lzf_decompress


class CoreTests(unittest.TestCase):
    def test_commands(self):
        base = {"kind": "live", "algorithm": "fast_lio", "log_directory": "/data", "params_path": "/p.yaml"}
        self.assertEqual(pipeline_command("run", base),
                         ["run", "live", "--algorithm", "fast_lio", "--desktop-cloud",
                          "--params-file", "/p.yaml", "--log-root", "/data"])
        base.update(kind="replay", pipeline_kind="fixed_map", fixed_map="/clean.map", driver=False)
        self.assertIn("--fixed-map", pipeline_command("run", base))
        self.assertIn("--no-driver", pipeline_command("run", base))
        base.update(pipeline_kind="pcd_map", config_path="/loc.yaml")
        self.assertEqual(pipeline_command("run", base),
                         ["run", "localize", "--config", "/loc.yaml", "--log-root", "/data", "--no-driver"])
        self.assertIn("--start-paused", bag_player_command("/bag", .5))
        self.assertEqual(raw_record_command("run", "/bag"), ["run", "record-raw", "/bag"])

    def test_units(self):
        for family, section in [("lio", "mapping"), ("livo2", "extrin_calib")]:
            document = {"/**": {"ros__parameters": {
                section: {"extrinsic_T": [.01, -.02, .03]},
                "static_confidence": {"max_rotation": math.pi / 2},
                "local_map": {"half_map_size": 100},
                "lio": {"beam_err": .15, "dept_err": .02}}}}
            display = convert_units(document, family, True)
            self.assertEqual(get_nested(display, section + ".extrinsic_T"), [1, -2, 3])
            self.assertAlmostEqual(get_nested(display, "static_confidence.max_rotation"), 90)
            self.assertEqual(get_nested(display, "lio.beam_err"), .15)
            self.assertEqual(get_nested(display, "local_map.half_map_size"), 100)
            self.assertIsInstance(get_nested(display, "local_map.half_map_size"), int)
            native = convert_units(display, family, False)
            self.assertAlmostEqual(get_nested(native, section + ".extrinsic_T")[1], -.02)
            self.assertAlmostEqual(get_nested(native, "static_confidence.max_rotation"), math.pi / 2)
        self.assertEqual(format_centimeters(2), "2.00 cm")
        self.assertEqual(format_degrees(1.234), "1.23°")

    def test_yaml_validation_and_presets(self):
        for text in ("hello", "/**: {}", "/**:\n  ros__parameters:\n    x: .nan"):
            with self.assertRaises(ValueError):
                parse_parameter_yaml(text)
        text = "/**:\n  ros__parameters:\n    initial_pose.x_cm: 12.34\n"
        self.assertEqual(get_nested(parse_parameter_yaml(text), "initial_pose.x_cm"), 12.34)
        with tempfile.TemporaryDirectory() as directory:
            path = save_yaml_preset(directory, "../safe/name", text)
            self.assertEqual(path.parent, Path(directory))
            self.assertEqual(parse_parameter_yaml(path.read_text()), parse_parameter_yaml(text))

    def test_legacy_integer_migration(self):
        reference = {"/**": {"ros__parameters": {"local_map": {"half_map_size": 100},
                                                "lio": {"max_iterations": 5}}}}
        text = ("# MID360 desktop units cm and deg\n/**:\n  ros__parameters:\n"
                "    local_map.half_map_size: 10000.0\n    lio.max_iterations: 7.0\n")
        upgraded, changes = upgrade_mapper_yaml(text, reference, "livo2")
        document = parse_parameter_yaml(upgraded)
        self.assertEqual(get_nested(document, "local_map.half_map_size"), 100)
        self.assertIsInstance(get_nested(document, "local_map.half_map_size"), int)
        self.assertEqual(get_nested(document, "lio.max_iterations"), 7)
        self.assertTrue(changes)
        self.assertEqual(upgrade_mapper_yaml(upgraded, reference, "livo2"), (upgraded, []))
        # Versioned files can intentionally use a larger voxel count.
        modern = text.replace("/**:", "# schema_version 2\n/**:")
        result, changes = upgrade_mapper_yaml(modern, reference, "livo2")
        self.assertEqual(get_nested(parse_parameter_yaml(result), "local_map.half_map_size"), 10000)
        self.assertFalse(changes)
        for bad in ("5.5", "true", "'five'"):
            with self.assertRaisesRegex(ValueError, "max_iterations.*整数"):
                upgrade_mapper_yaml(text.replace("7.0", bad), reference, "livo2")

    def test_paths(self):
        calls = []
        def converter(command, **kwargs):
            calls.append(command)
            return SimpleNamespace(stdout="/mnt/f/Visual Studying/map.pcd\n")
        self.assertEqual(to_wsl_path("F:\\Visual Studying\\map.pcd", converter), "/mnt/f/Visual Studying/map.pcd")
        self.assertEqual(calls[0], ["wslpath", "-a", "F:\\Visual Studying\\map.pcd"])
        self.assertEqual(to_wsl_path(r"\\wsl.localhost\Ubuntu\home\leonyeung\bags"), "/home/leonyeung/bags")
        self.assertEqual(to_wsl_path("/home/test"), "/home/test")
        self.assertEqual(to_wsl_path(""), "")

    def test_display_transform(self):
        reference = {"x_cm": 10, "y_cm": 20, "z_cm": 30, "yaw_deg": 90}
        result = transform_local_pose(100, 0, 5, 100, reference)
        self.assertEqual(result, {"x_cm": 10, "y_cm": 120, "z_cm": 35, "yaw_deg": -170})
        self.assertEqual(transform_local_trace([[0, 100, 0]], reference), [[-90, 20, 90]])

    def test_pcd_encodings_and_axis_order(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "test.pcd"
            header = "VERSION .7\nFIELDS extra z x y\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 2 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA "
            path.write_bytes((header + "ascii\n9 8 3 1 2\n9 8 6 4 5\n").encode())
            self.assertEqual(load_xyz(path).tolist(), [[1, 2, 3], [4, 5, 6]])
            path.write_bytes((header + "binary\n").encode() + struct.pack("<10f", 9, 8, 3, 1, 2, 9, 8, 6, 4, 5))
            self.assertEqual(load_xyz(path).tolist(), [[1, 2, 3], [4, 5, 6]])
            raw = struct.pack("<10f", 9, 8, 9, 8, 3, 6, 1, 4, 2, 5)
            packed = b"".join(bytes([len(raw[i:i + 32]) - 1]) + raw[i:i + 32] for i in range(0, len(raw), 32))
            path.write_bytes((header + "binary_compressed\n").encode() + struct.pack("<II", len(packed), len(raw)) + packed)
            self.assertEqual(load_xyz(path).tolist(), [[1, 2, 3], [4, 5, 6]])
            preview = make_preview(path)
            self.assertEqual(preview["point_count"], 2)
            self.assertEqual(len(base64.b64decode(preview["points_f32_b64"])), 16)
            self.assertEqual(preview["bounds_m"], [1, 2, 4, 5])
            self.assertEqual(_lzf_decompress(bytes([0, 65, 32, 0]), 4), b"AAAA")
            with self.assertRaises(ValueError):
                _lzf_decompress(bytes([0, 65, 32, 0]), 3)


if __name__ == "__main__":
    unittest.main()
