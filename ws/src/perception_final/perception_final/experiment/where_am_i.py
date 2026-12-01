#!/usr/bin/env python3
"""
where_am_i — [EXPERIMENT] print the robot pose in the map, ready to paste into experiment.yaml

  ros2 run perception_final where_am_i            # one line per second, Ctrl+C to stop

Use it to pick start / goal / segment points on the REAL map instead of the
drawing: drive (teleop) or carry the robot to the spot, wait until AMCL settles,
copy the printed [x, y, yaw_deg].
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from perception_final.common.utils import spin_node, yaw_from_quat


class WhereAmI(Node):

    def __init__(self):
        super().__init__('where_am_i')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_timer(1.0, self._tick)

    def _tick(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time())
        except Exception as e:
            print(f'waiting for map -> base_footprint TF ({type(e).__name__}) — is AMCL running '
                  'and the initial pose set?', flush=True)
            return
        tr = t.transform
        yaw = math.degrees(yaw_from_quat(tr.rotation))
        print(f'[{tr.translation.x:.3f}, {tr.translation.y:.3f}, {yaw:.1f}]', flush=True)


def main():
    spin_node(WhereAmI)


if __name__ == '__main__':
    main()
