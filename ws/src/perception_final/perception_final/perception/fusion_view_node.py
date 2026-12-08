#!/usr/bin/env python3
"""
fusion_view_node — [PERCEPTION / DEBUG] draw what the fusion "thinks" on top of the camera image

Use it to CHECK the camera mount in config/fusion.yaml before driving (tools/check_fusion.sh):
  - green floor lines at 0.5 / 1.0 / 1.5 / 2.0 m in front of the robot, computed from the
    mount (cam_z, cam_pitch, ...). Put tape on the floor at 1.0 m: the 1.0 m line must lie on it.
    Line too low in the image (closer to the robot) -> camera really looks more down -> increase
    cam_pitch; line too high -> decrease cam_pitch. Wrong at every distance -> check cam_z.
  - LiDAR points projected into the image, coloured by range (red near, blue far). They must lie
    ON objects (chair legs, a box, the walls) at about 17 cm height; a sideways shift means
    cam_yaw / cam_y is off.
  - YOLO boxes with the fused distance and its source (lidar / camera) from /fusion/objects.

Subscribes: /camera/image_raw, /scan_fixed, /detections, /fusion/objects
Publishes:  /fusion/debug_image (sensor_msgs/Image); optional OpenCV window (show_window)
Parameters: the same mount parameters as fusion_node (config/fusion.yaml) + show_window.
"""
import json
import math
import time

import cv2
import numpy as np
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray

from perception_final.common.utils import spin_node
from perception_final.perception import fusion_geometry as G


class FusionViewNode(Node):

    def __init__(self):
        super().__init__('fusion_view_node')
        p = self.declare_parameter
        for k, v in (('cam_x', 0.05), ('cam_y', 0.0), ('cam_z', 0.20), ('cam_roll', 0.0),
                     ('cam_pitch', 0.0), ('cam_yaw', 0.0), ('lidar_x', -0.032),
                     ('lidar_y', 0.0), ('lidar_z', 0.172), ('hfov_deg', 48.5)):
            p(k, v)
        p('show_window', True)
        p('max_rate', 5.0)       # [Hz] draw at most this often: 30 fps drawing cost CPU Nav2 needed (8 Dec)
        p('scan_topic', '/scan_fixed')
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g
        self.R_bc, self.t_bc = G.camera_to_base(g('cam_x'), g('cam_y'), g('cam_z'),
                                                g('cam_roll'), g('cam_pitch'), g('cam_yaw'))
        self.R_cb, self.t_cb = G.invert(self.R_bc, self.t_bc)
        self.lidar_off = np.array([g('lidar_x'), g('lidar_y'), g('lidar_z')])
        self.bridge = CvBridge()
        self.K = None
        self.last_draw = 0.0
        self.scan = None
        self.dets = []
        self.objs = []
        self.pub = self.create_publisher(Image, '/fusion/debug_image', 5)
        self.create_subscription(CameraInfo, '/camera/camera_info', self._on_info, qos_profile_sensor_data)
        self.create_subscription(LaserScan, g('scan_topic'), lambda m: setattr(self, 'scan', m),
                                 qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, '/detections', lambda m: setattr(self, 'dets', m.detections), 10)
        self.create_subscription(String, '/fusion/objects', lambda m: setattr(self, 'objs', json.loads(m.data)), 10)
        self.create_subscription(Image, '/camera/image_raw', self._on_image, qos_profile_sensor_data)
        self.get_logger().info('fusion_view: drawing floor lines, LiDAR points, YOLO boxes; '
                               'window=%s' % g('show_window'))

    def _on_info(self, m):
        if m.k[0] > 0:
            self.K = (m.k[0], m.k[4], m.k[2], m.k[5])

    def _proj(self, pts_base):
        K = self.K
        u, v, z = G.project(G.transform(pts_base, self.R_cb, self.t_cb), *K)
        return u, v, z

    def _on_image(self, msg):
        now = time.time()
        if now - self.last_draw < 1.0 / max(self.g('max_rate'), 0.1):
            return
        self.last_draw = now
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w = img.shape[:2]
        if self.K is None:
            f = (w / 2) / math.tan(math.radians(self.g('hfov_deg')) / 2)
            self.K = (f, f, w / 2, h / 2)
        # floor distance lines
        for d in (0.5, 1.0, 1.5, 2.0):
            ys = np.linspace(-1.0, 1.0, 41)
            pts = np.stack([np.full_like(ys, d), ys, np.zeros_like(ys)], 1)
            u, v, z = self._proj(pts)
            ok = (z > 0.05) & (u > -w) & (u < 2 * w) & (v > -h) & (v < 2 * h)
            line = np.stack([u[ok], v[ok]], 1).astype(np.int32)
            if len(line) > 1:
                cv2.polylines(img, [line], False, (0, 200, 0), 1)
                last = line[np.argmin(np.abs(line[:, 0] - w / 2))]
                cv2.putText(img, f'{d:.1f}m', (int(last[0]) + 3, int(last[1]) - 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 200, 0), 1)
        # LiDAR points
        if self.scan is not None:
            s = self.scan
            pts = G.scan_to_points(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)
            pts = pts + self.lidar_off
            r = np.hypot(pts[:, 0], pts[:, 1])
            u, v, z = self._proj(pts)
            for ui, vi, zi, ri in zip(u, v, z, r):
                if zi > 0.05 and 0 <= ui < w and 0 <= vi < h:
                    t = min(1.0, ri / 3.0)
                    cv2.circle(img, (int(ui), int(vi)), 2, (int(255 * t), 0, int(255 * (1 - t))), -1)
        # YOLO boxes + fused distance (matched by bearing)
        for d in self.dets:
            if not d.results:
                continue
            label = d.results[0].hypothesis.class_id
            cx, cy = d.bbox.center.position.x, d.bbox.center.position.y
            bw, bh = d.bbox.size_x, d.bbox.size_y
            bearing = math.degrees(math.atan2(self.K[2] - cx, self.K[0]))
            match = [o for o in self.objs if o['label'] == label]
            match.sort(key=lambda o: abs(o['bearing_deg'] - bearing))
            txt = label
            if match and abs(match[0]['bearing_deg'] - bearing) < 8:
                txt += f" {match[0]['distance']:.2f}m {match[0]['source']}"
            x1, y1 = int(cx - bw / 2), int(cy - bh / 2)
            cv2.rectangle(img, (x1, y1), (int(cx + bw / 2), int(cy + bh / 2)), (0, 255, 255), 1)
            cv2.putText(img, txt, (x1, max(10, y1 - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 255, 255), 1)
        out = self.bridge.cv2_to_imgmsg(img, 'bgr8')
        out.header = msg.header
        self.pub.publish(out)
        if self.g('show_window'):
            big = cv2.resize(img, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
            cv2.imshow('fusion check (q = quit)', big)
            if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
                raise KeyboardInterrupt

    def destroy_node(self):
        if self.g('show_window'):
            cv2.destroyAllWindows()
        super().destroy_node()


def main():
    spin_node(FusionViewNode)


if __name__ == '__main__':
    main()
