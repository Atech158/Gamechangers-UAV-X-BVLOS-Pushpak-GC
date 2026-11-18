#!/usr/bin/env python3
"""
Runs INSIDE the UAVSim container (ROS 2 Humble). Forwards one drone's camera topic to the mission stack on the host,
because the host's Python and ROS installation cannot share rclpy with the container.

Permitted input only: /<drone>/gimbal_cam/image_raw, read from the manifest (UAVSim manual sections 5.2 and 8).

Wire format: a 4-byte big-endian header length, a JSON header, then the raw image bytes. Frames are dropped rather
than queued if the host is not connected or not keeping up, so this process cannot slow the simulation further.
"""

import argparse
import json
import socket
import struct
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image


class Forwarder(Node):
    def __init__(self, args):
        super().__init__(f"uavx_camera_bridge_{args.uav_id}")
        self.args = args
        self.sock = None
        self.next_connect = 0.0
        self.seq = 0
        self.sent = 0
        self.dropped = 0
        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, args.topic, self.on_image, qos)

    def connect(self):
        now = time.monotonic()
        if self.sock is not None or now < self.next_connect:
            return
        self.next_connect = now + 1.0
        try:
            sock = socket.create_connection((self.args.host, self.args.port), timeout=1.0)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(2.0)
            self.sock = sock
            self.get_logger().info(f"connected to {self.args.host}:{self.args.port}")
        except OSError:
            self.sock = None

    def on_image(self, msg):
        self.seq += 1
        self.connect()
        if self.sock is None:
            self.dropped += 1
            return
        data = bytes(msg.data)
        header = json.dumps({
            "uav_id": self.args.uav_id, "topic": self.args.topic, "seq": self.seq,
            "stamp_s": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, "frame_id": msg.header.frame_id,
            "width": msg.width, "height": msg.height, "encoding": msg.encoding, "step": msg.step, "size": len(data),
        }).encode()
        try:
            self.sock.sendall(struct.pack(">I", len(header)) + header + data)
            self.sent += 1
        except OSError:
            self.dropped += 1
            try:
                self.sock.close()
            finally:
                self.sock = None


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument("--topic", required=True)
    parser.add_argument("--uav-id", required=True)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=15800)
    args = parser.parse_args()
    rclpy.init()
    node = Forwarder(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.get_logger().info(f"sent={node.sent} dropped={node.dropped}")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
