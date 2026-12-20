#!/usr/bin/env python3
"""Passive observer for Lightning localization. Does not publish motion commands."""
import csv
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
try:
    from rclpy.executors import ExternalShutdownException
except ImportError:  # Older ROS distributions use KeyboardInterrupt.
    ExternalShutdownException = KeyboardInterrupt
from rclpy.qos import QoSProfile
try:
    from rclpy.qos import ReliabilityPolicy
except ImportError:  # Foxy uses the older QoS-prefixed name.
    from rclpy.qos import QoSReliabilityPolicy as ReliabilityPolicy
from tf2_msgs.msg import TFMessage


def main():
    if len(sys.argv) not in (2, 3):
        sys.exit('usage: libraryf_observe.py OUTPUT.csv [STOP_FILE]')
    stop = Path(sys.argv[2]) if len(sys.argv) == 3 else None
    rclpy.init(args=[])
    node = rclpy.create_node("libraryf_observer")
    # Buffer a bounded burst of paired predictions after a workstation stall.
    # Preserve the actual arrival times and report gaps even if no sample is lost.
    qos = QoSProfile(depth=1600, reliability=ReliabilityPolicy.BEST_EFFORT)
    with Path(sys.argv[1]).open("x") as f:
        log = csv.writer(f)
        log.writerow(["stream", "wall_ns", "stamp_ns", "frame", "child", "x", "y", "z", "qx", "qy", "qz", "qw"])

        def emit(kind, header, child, p, q):
            stamp = header.stamp.sec * 1000000000 + header.stamp.nanosec
            log.writerow([kind, time.monotonic_ns(), stamp, header.frame_id, child,
                          p.x, p.y, p.z, q.x, q.y, q.z, q.w])
            f.flush()

        def pose(msg):
            emit("pose", msg.header, "", msg.pose.position, msg.pose.orientation)

        def tf(msg):
            for t in msg.transforms:
                if t.child_frame_id == "base_link":
                    emit("tf", t.header, t.child_frame_id, t.transform.translation, t.transform.rotation)

        node.create_subscription(PoseStamped, "/lightning/pose", pose, qos)
        node.create_subscription(TFMessage, "/lightning/tf", tf, qos)
        try:
            if stop is None:
                rclpy.spin(node)
            else:
                # A background child may inherit SIGINT ignored from its shell.
                while rclpy.ok() and not stop.exists():
                    rclpy.spin_once(node, timeout_sec=0.2)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
