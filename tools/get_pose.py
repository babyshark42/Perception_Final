#!/usr/bin/env python3
"""get_pose.py — print the robot pose in the map ONCE as "x y yaw_deg" (for scripts).

  python3 tools/get_pose.py                      # TF on /tf
  python3 tools/get_pose.py --relay              # TF on /tf_pc, /tf_static_pc (navigation.launch relay:=true)

Exit code 1 if map -> base_footprint is not available within 10 s (AMCL not running / no initial pose).
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def main():
    args = ['--ros-args', '-r', '/tf:=/tf_pc', '-r', '/tf_static:=/tf_static_pc'] if '--relay' in sys.argv else None
    rclpy.init(args=args)
    node = Node('get_pose')
    buf = Buffer()
    TransformListener(buf, node)
    t_end = time.time() + 10.0
    pose = None
    while time.time() < t_end and pose is None:
        rclpy.spin_once(node, timeout_sec=0.2)
        try:
            t = buf.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            continue
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        pose = (t.transform.translation.x, t.transform.translation.y, math.degrees(yaw))
    node.destroy_node()
    rclpy.try_shutdown()
    if pose is None:
        print('no map -> base_footprint TF (AMCL running? 2D Pose Estimate set?)', file=sys.stderr)
        sys.exit(1)
    print(f'{pose[0]:.3f} {pose[1]:.3f} {pose[2]:.1f}')


if __name__ == '__main__':
    main()
