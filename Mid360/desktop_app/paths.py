"""Path conversion helpers for paths shared between Windows and WSL."""

from pathlib import PurePosixPath
import os
import re
import subprocess


def to_wsl_path(value, converter=None):
    path = str(value).strip()
    if not path:
        return path
    unc = re.match(r"^\\\\(?:wsl\.localhost|wsl\$)\\([^\\]+)(.*)$", path, re.IGNORECASE)
    if unc:
        return unc.group(2).replace("\\", "/") or "/"
    if re.match(r"^[A-Za-z]:[\\/]", path):
        convert = converter or subprocess.run
        result = convert(["wslpath", "-a", path], check=True,
                         capture_output=True, text=True)
        path = result.stdout.strip()
    return str(PurePosixPath(os.path.expanduser(path)))
