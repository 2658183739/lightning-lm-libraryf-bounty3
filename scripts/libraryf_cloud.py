"""Check the M20 PointXYZIT input contract without importing ROS."""
import math
import struct


def inspect_cloud(msg):
    """Read a bounded sample, including row padding and unaligned timestamps."""
    fields = {f.name: (f.offset, f.datatype, f.count) for f in msg.fields}
    if len(fields) != len(msg.fields) or msg.is_bigendian:
        raise ValueError("expected distinct fields in a little-endian M20 PointCloud2")
    if (not msg.width or not msg.height or msg.row_step < msg.width * msg.point_step
            or len(msg.data) != msg.height * msg.row_step):
        raise ValueError("empty or truncated PointCloud2 or inconsistent stride")
    used = set()
    for key in ("x", "y", "z", "intensity", "timestamp"):
        offset, kind, count = fields.get(key, (-1, 0, 0))
        wanted, size = (8, 8) if key == "timestamp" else (7, 4)
        region = set(range(offset, offset + size))
        if (kind != wanted or count != 1 or offset < 0 or offset + size > msg.point_step
                or used.intersection(region)):
            raise ValueError("check M20 PointCloud2 field " + key + " (type, count, offset)")
        used.update(region)
    stamp = msg.header.stamp
    if stamp.nanosec >= 10**9:
        raise ValueError("invalid cloud header clock")
    head = stamp.sec + stamp.nanosec * 1e-9
    n = msg.width * msg.height
    count = min(512, n)
    offsets = []
    for i in range(count):
        row, col = divmod(i * (n - 1) // max(1, count - 1), msg.width)
        pos = row * msg.row_step + col * msg.point_step + fields["timestamp"][0]
        delta = (struct.unpack_from("<d", msg.data, pos)[0] - head) * 1000
        if math.isfinite(delta) and abs(delta) <= 350:
            offsets.append(delta)
    # Same clock window and central span as NormalizeRoboSenseClock. This
    # sample sees raw returns, before blind-range filtering and downsampling.
    offsets.sort()
    trim = len(offsets) // 100
    span = offsets[-1-trim] - offsets[trim] if offsets else 0.
    if len(offsets) < max(100, .8 * count) or span < 15:
        raise ValueError("check absolute FLOAT64 timestamp in seconds, header offset and scan duration "
                         "(%d/%d within 350 ms, span %.2f ms)" % (len(offsets), count, span))
    return dict(points=n, point_step=msg.point_step, timestamp_offset=fields["timestamp"][0],
                sampled=count, in_window=len(offsets), central_span_ms=round(span, 3))


def summarize(checks):
    ok = [item for item in checks if "error" not in item]
    issues = []
    if not ok:
        issues.append("no compatible M20 cloud: " + (checks[-1]["error"] if checks else "no sample"))
    return dict(samples=checks, valid=len(ok)), issues
