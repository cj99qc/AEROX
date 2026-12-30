#!/usr/bin/env python3
"""Replay a single-drone telemetry JSONL file onto ROS 2 and simulation /clock."""
import argparse
import json
import time
import sys

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String


class Replay(Node):
    def __init__(self, topic):
        super().__init__("aerox_single_telemetry_replay")
        self.telemetry = self.create_publisher(String, topic, 10)
        self.clock = self.create_publisher(Clock, "/clock", 10)

    def publish_record(self, line):
        data = json.loads(line)
        stamp = float(data["timestamp"])
        sec = int(stamp)
        nanosec = int(round((stamp-sec)*1_000_000_000))
        if nanosec == 1_000_000_000:
            sec, nanosec = sec+1, 0
        clock = Clock()
        clock.clock.sec, clock.clock.nanosec = sec, nanosec
        self.clock.publish(clock)
        message = String()
        message.data = json.dumps(data, separators=(",", ":"), sort_keys=True)
        self.telemetry.publish(message)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry_jsonl")
    parser.add_argument("--topic", default="/aerox/mission_contract")
    parser.add_argument("--rate", type=float, default=1.0,
                        help="wall-time playback multiplier (1.0 is real-time)")
    args = parser.parse_args()
    if args.rate <= 0:
        parser.error("--rate must be positive")
    rclpy.init()
    node = Replay(args.topic)
    try:
        previous = None
        with (sys.stdin if args.telemetry_jsonl == "-" else open(args.telemetry_jsonl, encoding="utf-8")) as source:
            for line in source:
                if not line.strip():
                    continue
                stamp = float(json.loads(line)["timestamp"])
                if previous is not None and args.telemetry_jsonl != "-":
                    time.sleep(max(0, stamp-previous)/args.rate)
                node.publish_record(line)
                rclpy.spin_once(node, timeout_sec=0)
                previous = stamp
        node.get_logger().info("Telemetry replay complete")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
