"""Check isolated ROS 2 replay input against recorded sensor headers, including duplicates."""
import sqlite3
import struct
from collections import Counter


TOPICS = {"/IMU": ("imu", "sensor_msgs/msg/Imu"),
          "/LIDAR/POINTS": ("lidar", "sensor_msgs/msg/PointCloud2")}


def header_ns(cdr):
    if len(cdr) < 12 or cdr[:2] not in (b"\0\0", b"\0\1"):
        raise ValueError("Expected a CDR1 sensor header")
    sec, ns = struct.unpack_from("<iI" if cdr[1] else ">iI", cdr, 4)
    if ns >= 10**9:
        raise ValueError("nanosec outside ROS range")
    return sec * 10**9 + ns


def compare(expected, observed):
    source, received = Counter(expected), Counter(observed)
    lost, extra = source - received, received - source
    def bounds(values):
        return [values[0], values[-1]] if values else []
    missing = []
    for i, stamp in enumerate(expected):
        if lost[stamp]:
            if len(missing) < 16:
                missing.append(dict(index=i, ns=stamp, repeated_stamp=source[stamp] > 1))
            lost[stamp] -= 1
    return dict(recorded=len(expected), received=len(observed), recorded_edges_ns=bounds(expected),
                received_edges_ns=bounds(observed), missing=len(expected) - sum((source & received).values()),
                missing_sample=missing, extra=sum(extra.values()), extra_sample_ns=list(extra)[:16],
                sequence_equal=observed == expected)


def check(bag, directory):
    import yaml
    try:
        meta = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    except yaml.YAMLError as exc:
        raise ValueError("Invalid rosbag metadata") from exc
    if (meta["storage_identifier"] != "sqlite3" or
            meta.get("compression_mode") not in (None, "", "none") or
            meta.get("compression_format") not in (None, "")):
        return dict(status="REVIEW", reason="Header verification requires uncompressed SQLite3")
    stamps = {key: [] for key, _ in TOPICS.values()}
    for name in meta["relative_file_paths"]:
        db = (bag / name).resolve()
        if bag.resolve() not in db.parents:
            raise ValueError("Invalid rosbag file path")
        conn = sqlite3.connect(db.as_uri() + "?mode=ro", uri=True)
        try:
            # Only fetch the header, never the point cloud body.
            for topic, (key, kind) in TOPICS.items():
                for tid, ttype, fmt in conn.execute(
                        "SELECT id,type,serialization_format FROM topics WHERE name=?", (topic,)):
                    if (ttype, fmt) != (kind, "cdr"):
                        raise ValueError("Unexpected sensor schema on " + topic)
                    rows = conn.execute("SELECT substr(data,1,12) FROM messages WHERE topic_id=? "
                                        "ORDER BY timestamp,id", (tid,))
                    stamps[key].extend(header_ns(row[0]) for row in rows)
        finally:
            conn.close()
    report = {}
    status = "CLEAN"
    for key, recorded in stamps.items():
        if not recorded:
            raise ValueError("No recorded " + key + " stamps")
        observed = [int(row) for row in (directory / (key + ".ns")).read_text().splitlines()]
        data = report[key] = compare(recorded, observed)
        if data["missing"] or data["extra"]:
            status = "FAIL"
        elif not data["sequence_equal"] and status == "CLEAN":
            status = "REVIEW"
    return dict(report, status=status)


def attach(report, bag, directory):
    try:
        item = check(bag, directory)
    except (OSError, ValueError, KeyError, TypeError, sqlite3.Error) as exc:
        item = dict(status="FAIL", reason=str(exc))
    report["sensor_headers"] = item
    if item["status"] == "FAIL":
        report["failures"].append("sensor timestamp verification failed")
        report["status"] = "FAIL"
    elif item["status"] == "REVIEW":
        report.setdefault("review", []).append("check sensor ordering or storage format")
        if report["status"] == "CLEAN":
            report["status"] = "REVIEW"
