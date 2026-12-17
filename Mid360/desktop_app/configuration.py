"""YAML helpers shared by the task editor and its tests."""

from copy import deepcopy
from pathlib import Path
import re
import math

import yaml


DISTANCE_PATHS = {
    "lio": ("filter_size_surf", "filter_size_map", "cube_side_length",
            "preprocess.blind", "mapping.det_range", "static_confidence.voxel_size",
            "static_confidence.max_translation", "mapping.extrinsic_T"),
    "livo2": ("extrin_calib.extrinsic_T", "extrin_calib.Pcl",
              "preprocess.filter_size_surf", "preprocess.blind", "lio.dept_err",
              "lio.voxel_size",
              "local_map.sliding_thresh", "publish.blind_rgb_points",
              "pcd_save.filter_size_pcd", "manual_weight.radius",
              "static_confidence.voxel_size", "static_confidence.max_translation"),
}
ANGLE_PATHS = {
    "lio": ("static_confidence.max_rotation",),
    "livo2": ("static_confidence.max_rotation",),
}


def parse_parameter_yaml(text):
    document = yaml.safe_load(text)
    if not isinstance(document, dict) or not isinstance(document.get("/**"), dict):
        raise ValueError("YAML 顶层需要 /** 参数节点")
    parameters = document["/**"].get("ros__parameters")
    if not isinstance(parameters, dict):
        raise ValueError("YAML 缺少 ros__parameters")
    validate_finite(document)
    return document


def validate_finite(value):
    if isinstance(value, dict):
        for child in value.values():
            validate_finite(child)
    elif isinstance(value, list):
        for child in value:
            validate_finite(child)
    elif isinstance(value, float) and not math.isfinite(value):
        raise ValueError("YAML 参数不能包含 NaN 或无穷大")


def dump_parameter_yaml(document):
    document = deepcopy(document)
    distance_names = set(name for paths in DISTANCE_PATHS.values() for name in paths)
    angle_names = set(name for paths in ANGLE_PATHS.values() for name in paths)

    def format_values(value, prefix=""):
        if isinstance(value, dict):
            return {key: format_values(child, f"{prefix}.{key}" if prefix else key)
                    for key, child in value.items()}
        name = prefix.removeprefix("/**.ros__parameters.")
        if (name in distance_names or name in angle_names
                or name.endswith("_cm") or name.endswith("_deg")):
            if isinstance(value, list):
                return [DisplayNumber(item) for item in value]
            if isinstance(value, (int, float)) and not isinstance(value, bool):
                return DisplayNumber(value)
        return value

    class DisplayNumber(float):
        pass

    class DisplayDumper(yaml.SafeDumper):
        pass

    DisplayDumper.add_representer(DisplayNumber, lambda dumper, value:
        dumper.represent_scalar("tag:yaml.org,2002:float", f"{value:.2f}"))
    return "# MID360 desktop units cm and deg\n# schema_version 2\n" + yaml.dump(
        format_values(document), Dumper=DisplayDumper, allow_unicode=True,
        sort_keys=False, default_flow_style=False)


def set_nested(document, dotted_name, value):
    current = document["/**"]["ros__parameters"]
    if dotted_name in current:
        current[dotted_name] = value
        return
    parts = dotted_name.split(".")
    for part in parts[:-1]:
        current = current.setdefault(part, {})
    current[parts[-1]] = value


def get_nested(document, dotted_name, default=None):
    current = document.get("/**", {}).get("ros__parameters", {})
    if dotted_name in current:
        return current[dotted_name]
    for part in dotted_name.split("."):
        if not isinstance(current, dict) or part not in current:
            return default
        current = current[part]
    return current


def normalize_integer_parameters(document, reference):
    """Preserve ROS integer types using the algorithm's shipped configuration."""
    result = deepcopy(document)

    def visit(value, prefix=""):
        if isinstance(value, dict):
            for key, child in value.items():
                visit(child, f"{prefix}.{key}" if prefix else key)
        elif isinstance(value, int) and not isinstance(value, bool):
            actual = get_nested(result, prefix)
            if actual is None:
                return
            if (isinstance(actual, bool) or not isinstance(actual, (int, float))
                    or not math.isfinite(actual) or int(actual) != actual):
                raise ValueError(f"算法参数 {prefix} 必须是整数，当前值为 {actual!r}")
            set_nested(result, prefix, int(actual))

    visit(reference["/**"]["ros__parameters"])
    return result


def upgrade_mapper_yaml(text, reference, family):
    document = parse_parameter_yaml(text)
    changes = []
    # The first desktop build multiplied this voxel count by 100 as a distance.
    name = "local_map.half_map_size"
    value = get_nested(document, name)
    default = get_nested(reference, name)
    if (family == "livo2" and text.startswith("# MID360 desktop")
            and "# schema_version " not in text and isinstance(value, float)
            and default == 100 and value == 10000.0):
        set_nested(document, name, default)
        changes.append("已修复旧版配置 local_map.half_map_size，10000.0 → 整数 100（体素数量）")
    document = normalize_integer_parameters(document, reference)
    return dump_parameter_yaml(document), changes


def _convert_value(value, factor):
    if isinstance(value, list):
        return [_convert_value(item, factor) for item in value]
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return round(value * factor, 8)
    return value


def convert_units(document, family, to_display):
    """Convert known native SI distances to or from the editor's cm/degree units."""
    converted = deepcopy(document)
    distance_factor = 100.0 if to_display else 0.01
    angle_factor = 180.0 / 3.141592653589793 if to_display else 3.141592653589793 / 180.0
    for name in DISTANCE_PATHS.get(family, ()):
        value = get_nested(converted, name)
        if value is not None:
            set_nested(converted, name, _convert_value(value, distance_factor))
    for name in ANGLE_PATHS.get(family, ()):
        value = get_nested(converted, name)
        if value is not None:
            set_nested(converted, name, _convert_value(value, angle_factor))
    return converted


def save_yaml_preset(directory, name, text):
    document = parse_parameter_yaml(text)
    clean_name = re.sub(r"[^A-Za-z0-9 _.-]+", "_", name).strip(" .")
    if not clean_name:
        raise ValueError("配置名称不能为空")
    path = Path(directory) / f"{clean_name}.yaml"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(dump_parameter_yaml(document), encoding="utf-8")
    return path
