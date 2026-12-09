#!/usr/bin/env python3
"""wait_topic.py — exit 0 as soon as ONE message arrives on a topic, 1 after a timeout.

  python3 tools/wait_topic.py /detections vision_msgs/msg/Detection2DArray 30

No ros2 daemon needed (the CLI `ros2 topic echo --once` fails when the daemon is stale).
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message


def main():
    topic, mtype = sys.argv[1], sys.argv[2]
    timeout = float(sys.argv[3]) if len(sys.argv) > 3 else 30.0
    rclpy.init()
    node = Node('wait_topic')
    got = []
    # sensor-data QoS (best effort) also receives from reliable publishers
    node.create_subscription(get_message(mtype), topic, lambda m: got.append(1), qos_profile_sensor_data)
    t_end = time.time() + timeout
    while not got and time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if got else 1)


if __name__ == '__main__':
    main()
