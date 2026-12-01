#!/usr/bin/env python3
"""
scan_fix_node — [LOCALIZATION] correct the LiDAR mounting yaw: /scan -> /scan_fixed

Background (Week 8): the LDS on our burger is mounted ~1.8 deg CCW from the
robot's forward axis. AMCL then thinks the robot points 1.8 deg off, and Nav2
drives ~3 cm/m sideways ("วิ่งเฉ"). Instead of editing the URDF on the robot we
rotate every scan on the PC.

How: a beam that the sensor reports at angle a is really at a + yaw_offset in
the robot frame, so we only shift angle_min / angle_max by +yaw_offset and keep
the same frame_id (base_scan). The ranges are untouched.

Every consumer (AMCL, costmaps, slam_toolbox, obstacle_tracker, runner) reads
/scan_fixed, so this node must run whenever the robot is used.

Subscribes:  in_topic   /scan        sensor_msgs/LaserScan (best effort)
Publishes:   out_topic  /scan_fixed  sensor_msgs/LaserScan

Parameters (config/localization.yaml):
  yaw_offset_deg   1.8    measured with Week 8 calibrate_odom.py (+ = LiDAR turned left)
  range_min_override 0.0  >0: drop returns closer than this (e.g. robot's own cables)
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import LaserScan

from perception_final.common.utils import spin_node


class ScanFixNode(Node):

    def __init__(self):
        super().__init__('scan_fix_node')
        self.declare_parameter('in_topic', '/scan')
        self.declare_parameter('out_topic', '/scan_fixed')
        self.declare_parameter('yaw_offset_deg', 1.8)
        self.declare_parameter('range_min_override', 0.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.offset = math.radians(g('yaw_offset_deg'))
        self.range_min = float(g('range_min_override'))

        # Publish RELIABLE: works for both best-effort subscribers (AMCL, costmaps,
        # slam_toolbox) and reliable ones (RViz default). The PC->PC hop is local.
        self.pub = self.create_publisher(LaserScan, g('out_topic'), 10)
        self.create_subscription(LaserScan, g('in_topic'), self._cb, qos_profile_sensor_data)
        # allow `ros2 param set /scan_fix_node yaw_offset_deg 2.0` while running
        self.add_on_set_parameters_callback(self._on_params)
        self.get_logger().info(
            f'{g("in_topic")} -> {g("out_topic")}  yaw offset {g("yaw_offset_deg"):+.2f} deg')

    def _on_params(self, params):
        for p in params:
            if p.name == 'yaw_offset_deg':
                self.offset = math.radians(p.value)
            elif p.name == 'range_min_override':
                self.range_min = float(p.value)
        return SetParametersResult(successful=True)

    def _cb(self, msg: LaserScan):
        msg.angle_min += self.offset
        msg.angle_max += self.offset
        if self.range_min > 0.0:
            msg.range_min = max(msg.range_min, self.range_min)
        self.pub.publish(msg)


def main():
    spin_node(ScanFixNode)


if __name__ == '__main__':
    main()
