"""Read common PCD encodings and produce a compact top-down map projection."""

import base64
import struct

import numpy as np


_TYPE_CODES = {("F", 4): "f4", ("F", 8): "f8",
               ("I", 1): "i1", ("I", 2): "i2", ("I", 4): "i4", ("I", 8): "i8",
               ("U", 1): "u1", ("U", 2): "u2", ("U", 4): "u4", ("U", 8): "u8"}
MAX_BYTES = 512 * 1024 * 1024


def _lzf_decompress(data, expected_size):
    if not 0 < expected_size <= MAX_BYTES:
        raise ValueError("PCD decompressed size exceeds the 512 MiB preview limit")
    output = bytearray()
    index = 0
    while index < len(data):
        control = data[index]
        index += 1
        if control < 32:
            length = control + 1
            end = index + length
            if end > len(data):
                raise ValueError("PCD LZF literal block is truncated")
            if len(output) + length > expected_size:
                raise ValueError("PCD LZF data exceeds its declared size")
            output.extend(data[index:end])
            index = end
            continue

        length = control >> 5
        offset = (control & 0x1F) << 8
        if length == 7:
            if index >= len(data):
                raise ValueError("PCD LZF back-reference is truncated")
            length += data[index]
            index += 1
        if index >= len(data):
            raise ValueError("PCD LZF back-reference is truncated")
        offset += data[index]
        index += 1
        reference = len(output) - offset - 1
        length += 2
        if reference < 0:
            raise ValueError("PCD LZF back-reference is invalid")
        if len(output) + length > expected_size:
            raise ValueError("PCD LZF data exceeds its declared size")
        pattern = output[reference:]
        output.extend((pattern * ((length + len(pattern) - 1) // len(pattern)))[:length])
    if len(output) != expected_size:
        raise ValueError(f"PCD decompressed to {len(output)} bytes, expected {expected_size}")
    return output


def _read_header(stream):
    header = {}
    total = 0
    while True:
        line = stream.readline(65537)
        total += len(line)
        if total > 65536:
            raise ValueError("PCD header exceeds 64 KiB")
        if not line:
            raise ValueError("PCD header ended before DATA")
        try:
            text = line.decode("ascii").strip()
        except UnicodeDecodeError as error:
            raise ValueError("PCD header is not ASCII") from error
        if not text or text.startswith("#"):
            continue
        parts = text.split()
        key = parts[0]
        header[key.upper()] = parts[1:]
        if key.upper() == "DATA":
            break
    return header


def validate_pcd_header(path):
    with open(path, "rb") as stream:
        header = _read_header(stream)
        fields = header.get("FIELDS", header.get("FIELD", []))
        if not {"x", "y", "z"} <= set(fields):
            raise ValueError("PCD must contain x, y and z fields")
        if int(header.get("POINTS", ["0"])[0]) <= 0:
            raise ValueError("PCD must contain at least one point")
        if header["DATA"][0].lower() not in {"ascii", "binary", "binary_compressed"}:
            raise ValueError("PCD DATA encoding is unsupported")
        if not stream.read(1):
            raise ValueError("PCD has no point data")
    return header


def load_xyz(path):
    with open(path, "rb") as stream:
        header = _read_header(stream)
        names = header.get("FIELDS", header.get("FIELD", []))
        sizes = [int(value) for value in header.get("SIZE", [])]
        types = header.get("TYPE", [])
        counts = [int(value) for value in header.get("COUNT", ["1"] * len(names))]
        points = int(header.get("POINTS", ["0"])[0])
        encoding = header["DATA"][0].lower()
        if not points or not names:
            raise ValueError("PCD must contain fields and at least one point")
        if not (len(names) == len(sizes) == len(types) == len(counts)):
            raise ValueError("PCD field metadata lengths do not match")
        if points < 1 or any(size <= 0 or count <= 0 for size, count in zip(sizes, counts)):
            raise ValueError("PCD has invalid dimensions")
        if points * sum(size * count for size, count in zip(sizes, counts)) > MAX_BYTES:
            raise ValueError("PCD exceeds the 512 MiB preview limit")
        try:
            indices = [names.index(axis) for axis in ("x", "y", "z")]
        except ValueError as error:
            raise ValueError("PCD must contain x, y and z fields") from error
        if any(counts[index] != 1 for index in indices):
            raise ValueError("PCD x, y and z fields must have COUNT 1")

        if encoding == "ascii":
            column_offsets = np.cumsum([0, *counts[:-1]])
            columns = np.loadtxt(stream, dtype=np.float64,
                                 usecols=[int(column_offsets[index]) for index in indices], ndmin=2)
            if columns.shape[0] != points:
                raise ValueError("PCD point count does not match its header")
            columns = columns[np.isfinite(columns).all(axis=1)]
            if not len(columns):
                raise ValueError("PCD contains no finite XYZ points")
            return columns

        offsets = []
        offset = 0
        for size, count in zip(sizes, counts):
            offsets.append(offset)
            offset += size * count
        coordinates = []

        if encoding == "binary":
            point_step = offset
            raw = stream.read(points * point_step)
            if len(raw) != points * point_step:
                raise ValueError("PCD binary point data is truncated")
            for field_index in indices:
                code = _TYPE_CODES.get((types[field_index].upper(), sizes[field_index]))
                if code is None:
                    raise ValueError("PCD coordinate type is unsupported")
                coordinates.append(np.ndarray(
                    (points,), dtype=np.dtype("<" + code), buffer=raw,
                    offset=offsets[field_index], strides=(point_step,)))
        elif encoding == "binary_compressed":
            packed = stream.read(8)
            if len(packed) != 8:
                raise ValueError("PCD compressed block header is truncated")
            compressed_size, uncompressed_size = struct.unpack("<II", packed)
            if compressed_size > MAX_BYTES:
                raise ValueError("PCD compressed block exceeds the preview limit")
            compressed = stream.read(compressed_size)
            if len(compressed) != compressed_size:
                raise ValueError("PCD compressed point data is truncated")
            expected_size = points * offset
            if uncompressed_size != expected_size:
                raise ValueError("PCD compressed point size does not match its header")
            raw = _lzf_decompress(compressed, uncompressed_size)
            field_offset = 0
            fields = {}
            for field_index, (size, count) in enumerate(zip(sizes, counts)):
                code = _TYPE_CODES.get((types[field_index].upper(), size))
                if code is None:
                    raise ValueError("PCD field type is unsupported")
                if field_index in indices:
                    fields[field_index] = np.frombuffer(
                        raw, dtype=np.dtype("<" + code), count=points, offset=field_offset)
                field_offset += points * size * count
            coordinates = [fields[index] for index in indices]
        else:
            raise ValueError(f"PCD DATA encoding '{encoding}' is unsupported")

        result = np.column_stack(coordinates).astype(np.float64, copy=False)
        if not np.isfinite(result).all():
            result = result[np.isfinite(result).all(axis=1)]
        if not len(result):
            raise ValueError("PCD contains no finite XYZ points")
        return result


def make_preview(path, resolution_m=0.08, max_points=90000):
    xyz = load_xyz(path)
    xy = xyz[:, :2]
    minimum = xy.min(axis=0)
    maximum = xy.max(axis=0)
    view_minimum, view_maximum = np.quantile(xy, [.001, .999], axis=0)
    cells = np.floor((xy - minimum) / resolution_m).astype(np.int64)
    unique = np.unique(cells, axis=0)
    if len(unique) > max_points:
        selection = np.linspace(0, len(unique) - 1, max_points, dtype=np.int64)
        unique = unique[selection]
    projected = (minimum + (unique + 0.5) * resolution_m).astype("<f4")
    return {
        "bounds_m": [float(minimum[0]), float(minimum[1]),
                     float(maximum[0]), float(maximum[1])],
        "view_bounds_m": [float(view_minimum[0]), float(view_minimum[1]),
                          float(view_maximum[0]), float(view_maximum[1])],
        "resolution_cm": round(resolution_m * 100, 2),
        "point_count": int(len(projected)),
        "points_f32_b64": base64.b64encode(projected.tobytes()).decode("ascii"),
    }
