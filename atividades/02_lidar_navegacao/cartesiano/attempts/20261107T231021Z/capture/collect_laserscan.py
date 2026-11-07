#!/usr/bin/env python3
"""Collect unmodified LaserScan messages; non-finite values use JSON strings."""
import argparse
import datetime as dt
import hashlib
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def utc():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def serial_number(value):
    value = float(value)
    if math.isnan(value):
        return "NaN"
    if math.isinf(value):
        return "Infinity" if value > 0 else "-Infinity"
    return value


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--source", required=True)
    parser.add_argument("--topic", required=True)
    parser.add_argument("--count", type=int, default=20)
    parser.add_argument("--warmup-seconds", type=float, default=1.0)
    parser.add_argument("--timeout-seconds", type=float, default=70.0)
    args = parser.parse_args()
    source = json.loads(Path(args.source).read_text())
    source.update({"capture_started_utc": utc(), "collector_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                   "topic": args.topic, "requested_scans": args.count, "warmup_seconds_after_first_message": args.warmup_seconds,
                   "timeout_seconds": args.timeout_seconds, "qos": {"reliability": "BEST_EFFORT", "durability": "VOLATILE", "history": "KEEP_LAST", "depth": 5}})
    rclpy.init()
    node = Node("lidar_pratica_collector")
    scans, reception = [], []
    first_time = None
    ignored = 0

    def receive(msg):
        nonlocal first_time, ignored
        now = time.monotonic()
        if first_time is None:
            first_time = now
        if now - first_time < args.warmup_seconds:
            ignored += 1
            return
        if len(scans) >= args.count:
            return
        scan = {"header": {"stamp": {"sec": msg.header.stamp.sec, "nanosec": msg.header.stamp.nanosec}, "frame_id": msg.header.frame_id}}
        for key in ("angle_min", "angle_max", "angle_increment", "time_increment", "scan_time", "range_min", "range_max"):
            scan[key] = serial_number(getattr(msg, key))
        scan["ranges"] = [serial_number(x) for x in msg.ranges]
        scan["intensities"] = [serial_number(x) for x in msg.intensities]
        scans.append(scan)
        reception.append({"scan_index": len(scans) - 1, "received_utc": utc(), "since_first_message_seconds": now - first_time})
        print(f"Captured {len(scans)}/{args.count}, {len(scan['ranges'])} beams, stamp={msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}", flush=True)

    subscription = node.create_subscription(LaserScan, args.topic, receive, qos_profile_sensor_data)
    started = time.monotonic()
    try:
        while len(scans) < args.count and time.monotonic() - started < args.timeout_seconds:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        source.update({"capture_finished_utc": utc(), "received_scans": len(scans), "warmup_messages_discarded": ignored,
                       "complete": len(scans) == args.count, "wall_elapsed_seconds": time.monotonic() - started,
                       "reception": reception})
        output = Path(args.output)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps({"source": source, "scans": scans}, indent=2, allow_nan=False) + "\n")
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if source["complete"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
