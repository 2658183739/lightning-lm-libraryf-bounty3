#!/usr/bin/env python3
"""Resume an isolated local rosbag player once both sensor paths are visible."""
import json
from pathlib import Path
import sys
import time

import rclpy
from rosbag2_interfaces.srv import IsPaused, Resume


def main(mode):
    target = {"slam": "lightning_slam", "localize": "lightning_localization"}[mode]
    rclpy.init(args=[])
    node = rclpy.create_node("libraryf_replay_gate")
    try:
        start = time.monotonic()
        paused = node.create_client(IsPaused, "/rosbag2_player/is_paused")
        resume = node.create_client(Resume, "/rosbag2_player/resume")
        def call(client, request):
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=3.)
            if not future.done():
                raise RuntimeError("Player service did not respond")
            return future.result()
        stable = None
        conflict = {}
        while time.monotonic() - start < 30:
            rclpy.spin_once(node, timeout_sec=.1)
            ready = paused.service_is_ready() and resume.service_is_ready()
            for topic, expected in (("/LIDAR/POINTS", "sensor_msgs/msg/PointCloud2"),
                                    ("/IMU", "sensor_msgs/msg/Imu")):
                pubs = node.get_publishers_info_by_topic(topic)
                subs = node.get_subscriptions_info_by_topic(topic)
                # Discovery can report an anonymous endpoint before the node graph
                # catches up. Never resume during ambiguity, including duplicate players.
                if len(pubs) > 1 or any(p.node_name != "rosbag2_player" for p in pubs):
                    now = time.monotonic()
                    if now - conflict.setdefault(topic, now) > 2.0:
                        raise RuntimeError("Unexpected publishers on %s: %s" %
                                           (topic, [p.node_name for p in pubs]))
                    ready = False
                else:
                    conflict.pop(topic, None)
                ready = (ready and len(pubs) == 1 and pubs[0].topic_type == expected and
                         any(s.node_name == target and s.topic_type == expected for s in subs))
            if mode == "localize":
                for topic in ("/lightning/pose", "/lightning/tf"):
                    ready = ready and any(s.node_name == "libraryf_observer"
                                          for s in node.get_subscriptions_info_by_topic(topic))
            if ready:
                marker = Path("readers.ready")
                ready = marker.is_file() and marker.read_text().strip() == "matched"
            now = time.monotonic()
            stable = (stable or now) if ready else None
            if stable is not None and now - stable >= 2.0:
                if not call(paused, IsPaused.Request()).paused:
                    raise RuntimeError("Expected a paused player")
                call(resume, Resume.Request())
                Path("ready.json").write_text(json.dumps(dict(target=target, matched_readers=True, wait_s=now-start,
                                                               graph_stable_s=now-stable), indent=2))
                return
        raise RuntimeError("Timed out waiting for the player, estimator or observer")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv[1])
