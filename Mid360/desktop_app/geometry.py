"""Coordinate transforms used only by the desktop map canvas."""

import math


def wrap_degrees(angle):
    return (angle + 180.0) % 360.0 - 180.0


def transform_local_pose(x_cm, y_cm, z_cm, yaw_deg, reference_pose):
    """Express a local pose in a user-supplied map reference frame."""
    angle = math.radians(reference_pose["yaw_deg"])
    cosine, sine = math.cos(angle), math.sin(angle)
    return {
        "x_cm": round(reference_pose["x_cm"] + cosine * x_cm - sine * y_cm, 2),
        "y_cm": round(reference_pose["y_cm"] + sine * x_cm + cosine * y_cm, 2),
        "z_cm": round(reference_pose["z_cm"] + z_cm, 2),
        "yaw_deg": round(wrap_degrees(reference_pose["yaw_deg"] + yaw_deg), 2),
    }


def transform_local_trace(trace, reference_pose):
    return [
        [pose["x_cm"], pose["y_cm"], pose["yaw_deg"]]
        for pose in (transform_local_pose(x, y, 0.0, yaw, reference_pose)
                     for x, y, yaw in trace)
    ]


def format_centimeters(value):
    return f"{float(value):.2f} cm"


def format_degrees(value):
    return f"{float(value):.2f}°"
