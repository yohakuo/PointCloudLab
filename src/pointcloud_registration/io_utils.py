"""Point-cloud file hashing and lossless scalar PLY subset export."""

from __future__ import annotations

import hashlib
from pathlib import Path

import numpy as np


def sha256_file(path: Path | str) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def write_scalar_ply_subset(source_path: Path, output_path: Path, raw_indices: np.ndarray, scale: float) -> dict:
    """Preserve every scalar vertex property, including alpha; XYZ becomes float64 metres.

    Deliberately rejects list properties/non-vertex elements instead of silently
    discarding attributes. Supports binary endian variants and ASCII point PLYs.
    """
    types = {
        "char": "i1", "uchar": "u1", "short": "i2", "ushort": "u2",
        "int": "i4", "uint": "u4", "float": "f4", "double": "f8",
        "int8": "i1", "uint8": "u1", "int16": "i2", "uint16": "u2",
        "int32": "i4", "uint32": "u4", "float32": "f4", "float64": "f8",
    }
    props = []
    count = None
    encoding = None
    element = None
    with Path(source_path).open("rb") as stream:
        if stream.readline().strip() != b"ply":
            raise ValueError("not a PLY")
        while True:
            raw = stream.readline()
            if not raw:
                raise ValueError("incomplete PLY header")
            line = raw.decode("ascii").strip().split()
            if not line:
                continue
            if line[0] == "format":
                encoding = line[1]
            if line[0] == "element":
                element = line[1]
                if element != "vertex" and int(line[2]):
                    raise ValueError("only scalar vertex PLY supported")
                if element == "vertex":
                    count = int(line[2])
            if line[0] == "property" and element == "vertex":
                if line[1] not in types:
                    raise ValueError("unsupported/list PLY property")
                props.append((line[2], line[1]))
            if line[0] == "end_header":
                break
        endian = ">" if encoding == "binary_big_endian" else "<"
        dtype = np.dtype([(name, endian + types[typ]) for name, typ in props])
        if encoding == "ascii":
            records = np.loadtxt(stream, dtype=dtype, max_rows=count, ndmin=1)
        elif encoding in ("binary_little_endian", "binary_big_endian"):
            records = np.fromfile(stream, dtype=dtype, count=count)
        else:
            raise ValueError("unsupported PLY encoding")
    if len(records) != count:
        raise ValueError("truncated PLY vertices")
    selected = records[np.asarray(raw_indices, dtype=np.int64)]
    out_type = np.dtype([(name, "<f8" if name in ("x", "y", "z") else "<" + types[typ]) for name, typ in props])
    result = np.empty(len(selected), dtype=out_type)
    for name, _ in props:
        result[name] = selected[name].astype(float) * scale if name in ("x", "y", "z") else selected[name]
    header = [
        "ply",
        "format binary_little_endian 1.0",
        "comment original index subset; XYZ converted to metres about origin",
        f"element vertex {len(result)}",
    ]
    header += [f'property {"double" if name in ("x", "y", "z") else typ} {name}' for name, typ in props]
    output_path = Path(output_path)
    with output_path.open("wb") as stream:
        stream.write(("\n".join(header + ["end_header"]) + "\n").encode("ascii"))
        result.tofile(stream)
    # Verify every attribute against the selected original records, not just XYZ.
    with output_path.open("rb") as stream:
        while stream.readline().strip() != b"end_header":
            pass
        reread = np.fromfile(stream, dtype=out_type, count=len(result))
    if reread.tobytes() != result.tobytes():
        raise OSError("PLY attribute roundtrip mismatch")
    return {"properties_preserved": [name for name, _ in props], "all_properties_reread_verified": True}
