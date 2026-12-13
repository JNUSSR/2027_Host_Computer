"""Algorithm identities shared by the MID360 command-line tools."""

from dataclasses import dataclass
from pathlib import Path


PROJECT = Path(__file__).resolve().parent.parent


@dataclass(frozen=True)
class Algorithm:
    label: str
    package: str
    executable: str
    config: str
    family: str
    topic_name: str

    @property
    def source(self):
        return PROJECT / "algorithms" / self.package


ALGORITHMS = {
    "fast_lio": Algorithm("FAST-LIO 基线", "fast_lio", "fastlio_mapping",
                          "mid360.yaml", "lio", "fastlio"),
    "fast_lio_weighted": Algorithm(
        "FAST-LIO 静态可信度加权", "fast_lio_weighted", "fastlio_mapping",
        "mid360.yaml", "lio", "fast_lio_weighted"),
    "fast_livo2": Algorithm("FAST-LIVO2 雷达＋IMU", "fast_livo2", "fastlivo_mapping",
                            "mid360_recorded.yaml", "livo2", "fastlivo2"),
}
ALIASES = {
    "lio": "fast_lio",
    "fastlio": "fast_lio",
    "livo2": "fast_livo2",
    "fastlivo2": "fast_livo2",
}
BOTH = ("fast_lio", "fast_livo2")
CHOICES = (*ALGORITHMS, *ALIASES, "both")


def select_algorithms(value):
    if value == "both":
        return list(BOTH)
    name = ALIASES.get(value, value)
    if name not in ALGORITHMS:
        raise ValueError(f"Unknown algorithm: {value}")
    return [name]
