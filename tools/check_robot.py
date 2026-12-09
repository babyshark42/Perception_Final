#!/usr/bin/env python3
"""check_robot.py — is the robot's data arriving, fast enough and fresh enough?

  python3 ~/Perception_Final/tools/check_robot.py          # prints a verdict, exit 0 = OK
  python3 ~/Perception_Final/tools/check_robot.py --camera # also the robot camera (fusion)

Waits up to 20 s for discovery (a phone hotspot can delay it by seconds), then
listens for 5 s and reports, for /odom and /scan:
  rate   messages per second       (odom ~20 Hz, scan ~5 Hz)
  delay  PC time - message stamp   (must be small; 2026-12-02 /odom was 2 s late
                                     and Nav2 reported success without moving)
Exit code 1 when something is wrong, so scripts can wait on it.
"""
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, LaserScan
try:
    from turtlebot3_msgs.msg import SensorState
except ImportError:
    SensorState = None

LIMITS = {'/odom': (10.0, 0.5), '/scan': (3.0, 0.5)}   # min rate [Hz], max median delay [s]
CAMERA = ('/image_raw/compressed', 5.0, 0.5)


def main():
    limits = dict(LIMITS)
    if '--camera' in sys.argv:
        limits[CAMERA[0]] = CAMERA[1:]
    rclpy.init()
    node = Node('check_robot')
    data = {k: [] for k in limits}

    def cb(topic):
        def f(m):
            now = time.time()
            data[topic].append((now, now - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)))
        return f

    node.create_subscription(Odometry, '/odom', cb('/odom'), 20)
    node.create_subscription(LaserScan, '/scan', cb('/scan'), qos_profile_sensor_data)
    state = {}
    if SensorState is not None:
        node.create_subscription(SensorState, '/sensor_state',
                                 lambda m: state.update(torque=m.torque, battery=m.battery),
                                 qos_profile_sensor_data)
    if CAMERA[0] in limits:
        node.create_subscription(CompressedImage, CAMERA[0], cb(CAMERA[0]), qos_profile_sensor_data)

    t0 = time.time()
    while time.time() - t0 < 20.0 and not all(data.values()):   # discovery (hotspot: up to ~15 s)
        rclpy.spin_once(node, timeout_sec=0.1)
    for v in data.values():
        v.clear()
    t1 = time.time()
    while time.time() - t1 < 5.0:                                # measurement
        rclpy.spin_once(node, timeout_sec=0.05)

    ok = True
    for topic, (min_rate, max_delay) in limits.items():
        v = data[topic]
        if not v:
            print(f'{topic:22s}  NO DATA')
            ok = False
            continue
        rate = len(v) / 5.0
        delays = sorted(d for _, d in v)
        med = delays[len(delays) // 2]
        good = rate >= min_rate and med <= max_delay
        ok &= good
        print(f'{topic:22s}  {rate:5.1f} Hz  delay median {med:+.2f} s  max {delays[-1]:+.2f} s  '
              f'{"OK" if good else "BAD"}')
    meds = [sorted(d for _, d in v)[len(v) // 2] for v in data.values() if v]
    if meds and min(abs(m) for m in meds) > 1.0:
        off = min(meds, key=abs)
        # every topic late by the same amount = the robot clock is behind (or ahead) of the PC
        print(f'!! every topic is {off:+.1f} s ({off / 86400:+.2f} days) off: this is the ROBOT CLOCK, '
              f'not WiFi. The Pi has no RTC; without internet/NTP it keeps an old time.\n'
              f'   fix (in a terminal ON THE ROBOT):  sudo date -s "{round(off):+d} seconds"   '
              f'then restart bringup + camera and run this check again\n'
              f'   (not ssh "sudo date -s @$(date +%s)": the PC time is taken BEFORE you type the passwords,\n'
              f'    so the robot ends up behind by the typing time)')
    if state:
        good = state['torque']
        ok &= good
        print(f"motors                  torque {'ON' if good else 'OFF'}  battery {state['battery']:.2f} V  "
              f"{'OK' if good else 'BAD'}")
        if not good:
            # 8 Dec: OpenCR had no 12 V when bringup started -> torque off, robot never moved
            print('!! motor torque is OFF (OpenCR had no 12 V at bringup?). On the robot:\n'
                  '   ros2 service call /motor_power std_srvs/srv/SetBool "{data: true}"')
    print('ROBOT OK' if ok else 'ROBOT NOT OK')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
