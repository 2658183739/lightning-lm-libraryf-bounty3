"""Read the saved Lightning-LM PCD coordinates for evaluation and plotting."""

from pathlib import Path

import numpy as np


def lzf_decompress(data: bytes, expected_size: int) -> bytes:
    import ctypes as c
    try:
        f = c.CDLL("libpcl_io.so")._ZN3pcl13lzfDecompressEPKvjPvj
    except (OSError, AttributeError):
        pass
    else:
        f.argtypes = [c.c_char_p, c.c_uint, c.c_void_p, c.c_uint]
        f.restype = c.c_uint
        buf = c.create_string_buffer(expected_size)
        if f(data,len(data),buf,expected_size) != expected_size:
            raise ValueError("PCL LZF size mismatch")
        return buf
    output = bytearray()
    index = 0
    while index < len(data):
        control = data[index]
        index += 1
        if control < 32:
            length = control + 1
            output.extend(data[index : index + length])
            index += length
            continue

        length = control >> 5
        reference = len(output) - ((control & 0x1F) << 8) - 1
        if length == 7:
            length += data[index]
            index += 1
        reference -= data[index]
        index += 1
        length += 2
        for _ in range(length):
            output.append(output[reference])
            reference += 1

    if len(output) != expected_size:
        raise ValueError(f"LZF size mismatch: got {len(output)}, expected {expected_size}")
    return bytes(output)


def read_pcd_xyz(path: Path) -> np.ndarray:
    with path.open("rb") as stream:
        header_lines = []
        while True:
            line = stream.readline()
            if not line:
                raise ValueError(f"Missing DATA header in {path}")
            header_lines.append(line.decode("ascii").strip())
            if header_lines[-1].startswith("DATA "):
                break
        header = {line.split(maxsplit=1)[0]: line.split(maxsplit=1)[1]
                  for line in header_lines if " " in line}
        fields = header["FIELDS"].split()
        sizes = [int(value) for value in header["SIZE"].split()]
        types = header["TYPE"].split()
        counts = [int(value) for value in header.get("COUNT", " ".join(["1"] * len(fields))).split()]
        points = int(header["POINTS"])
        data_kind = header["DATA"]
        body = b"".join(iter(lambda: stream.read(262144), b""))

    if data_kind == "binary_compressed":
        compressed_size = int.from_bytes(body[:4], "little")
        uncompressed_size = int.from_bytes(body[4:8], "little")
        if compressed_size+8!=len(body) or uncompressed_size!=points*sum(s*n for s,n in zip(sizes,counts)):
            raise ValueError(f"Payload length mismatch: {path}")
        raw = lzf_decompress(body[8 : 8 + compressed_size], uncompressed_size)
        offsets = {}
        field_offset = 0
        for name, size, count in zip(fields, sizes, counts):
            offsets[name] = (field_offset, size, count)
            field_offset += points * size * count
        coordinate_columns = []
        for name in ("x", "y", "z"):
            offset, size, _ = offsets[name]
            if types[fields.index(name)] != "F" or size != 4:
                raise ValueError(f"Unsupported {name} field in {path}")
            coordinate_columns.append(np.frombuffer(raw, dtype="<f4", count=points, offset=offset))
        xyz = np.column_stack(coordinate_columns)
    elif data_kind == "binary":
        dtype = np.dtype([(name, ("<f4" if kind == "F" else "<i4"), (count,))
                          for name, kind, count in zip(fields, types, counts)])
        rows = np.frombuffer(body, dtype=dtype, count=points)
        xyz = np.column_stack([rows[name].reshape(points, -1)[:, 0] for name in ("x", "y", "z")])
    else:
        raise ValueError(f"Unsupported PCD encoding {data_kind} in {path}")

    return xyz[np.isfinite(xyz).all(axis=1)].astype(np.float64, copy=False)


def sample(points: np.ndarray, maximum: int, seed: int) -> np.ndarray:
    if len(points) <= maximum:
        return points
    indices = np.random.default_rng(seed).choice(len(points), maximum, replace=False)
    return points[indices]
