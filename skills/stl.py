"""Read binary or ASCII STL vertices without extra dependencies."""

import struct
from pathlib import Path

import numpy as np


def read_stl_vertices(path):
    data = Path(path).read_bytes()
    if len(data) >= 84:
        count = struct.unpack("<I", data[80:84])[0]
        if 84 + count * 50 == len(data):
            rows = np.frombuffer(data[84:84 + count * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
            return np.unique(rows["v"].reshape(-1, 3).astype(float), axis=0)
    values = [line.split()[1:4] for line in data.decode(errors="ignore").splitlines() if line.strip().startswith("vertex")]
    return np.unique(np.array(values, dtype=float), axis=0)
