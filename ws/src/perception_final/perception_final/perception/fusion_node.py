#!/usr/bin/env python3
"""
fusion_node — [PERCEPTION] camera + LiDAR fusion that Nav2 can drive with

What each sensor knows
  camera (YOLO, vision/yolo_tracker_node)  WHAT the object is (bottle, person, ...) and its
                                           bearing (pixel column), but not its distance
  LiDAR  (/scan_fixed)                     exact distance, but no idea what it hit, and it
                                           misses transparent objects (laser passes through
                                           the clear bottle - assignment 10, run 9) and
                                           anything lower than the scan plane (~17 cm)

How they are fused, per YOLO detection of a class listed in `classes`
  1. LiDAR points are projected into the image (fusion_geometry.lidar_points_in_box).
     >= min_lidar_points inside the box -> position = near surface of those points
     (source "lidar").
     LiDAR hits much farther than where the box touches the floor are rejected first:
     they are the wall BEHIND a transparent bottle, seen through it (found in the sim test:
     the bottle at 1.0 m was reported at 3.04 m, the wall behind it).
  2. Otherwise the bottom-centre of the box is intersected with the floor
     (fusion_geometry.ground_point) -> position from the camera alone (source "camera").
  3. The object gets a radius from its class (`radius_<class>`); people get an extra
     social margin, so Nav2 keeps more distance from a person than from a box.

Output to Nav2
  /fusion/scan     sensor_msgs/LaserScan, frame base_link, covering the camera's field of
                   view. Bearings blocked by an object hold the distance of its near surface,
                   every other bearing is +inf ("seen free"). Nav2 uses it as a SEPARATE
                   costmap layer (config/nav2/fusion_layer.yaml): the real LiDAR scan would
                   otherwise erase a transparent bottle again, because its rays pass through.
  /fusion/objects  std_msgs/String JSON list (label, id, x, y, distance, bearing_deg, source)
  /fusion/markers  visualization_msgs/MarkerArray for RViz

Parameters (config/fusion.yaml): camera mount, classes and radii, ranges, hold time.
"""
import json
import math
import time

import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, LaserScan
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import Marker, MarkerArray

from perception_final.common.utils import spin_node
from perception_final.perception import fusion_geometry as G

COLORS = {'person': (1.0, 0.3, 0.1), 'bottle': (0.2, 0.6, 1.0)}


class FusionNode(Node):

    def __init__(self):
        super().__init__('fusion_node')
        p = self.declare_parameter
        p('detections_topic', '/detections')
        p('camera_info_topic', '/camera/camera_info')
        p('scan_topic', '/scan_fixed')
        p('base_frame', 'base_link')
        # camera mount relative to base_link (z = lens height above the floor) [m, rad]
        p('cam_x', 0.05)
        p('cam_y', 0.0)
        p('cam_z', 0.20)
        p('cam_roll', 0.0)
        p('cam_pitch', 0.0)
        p('cam_yaw', 0.0)
        # LiDAR (base_scan) position relative to base_link
        p('lidar_x', -0.032)
        p('lidar_y', 0.0)
        p('lidar_z', 0.172)
        p('hfov_deg', 48.5)                # fallback when no camera_info
        p('classes', ['bottle', 'person', 'cup', 'chair', 'backpack', 'suitcase'])
        p('radius_default', 0.06)
        p('radius_bottle', 0.05)
        p('radius_person', 0.20)
        p('person_margin', 0.25)           # extra clearance around people [m]
        p('min_score', 0.35)
        p('min_lidar_points', 3)
        p('box_margin_px', 4)
        p('lidar_near_percentile', 20.0)
        p('ground_max_range', 2.0)         # trust camera-only ranging up to here [m]
        p('background_gap', 0.30)          # LiDAR hits farther than floor contact + this ...
        p('background_ratio', 0.30)        # ... (or + this fraction of it) are background
        p('max_scan_age', 0.5)
        p('hold_time', 0.4)                # keep an object this long after its last detection
        p('scan_margin_deg', 3.0)          # virtual scan = camera FOV + this on each side
        p('scan_increment_deg', 0.5)
        p('scan_range_max', 3.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g

        self.R_bc, self.t_bc = G.camera_to_base(g('cam_x'), g('cam_y'), g('cam_z'),
                                                g('cam_roll'), g('cam_pitch'), g('cam_yaw'))
        self.lidar_off = np.array([g('lidar_x'), g('lidar_y'), g('lidar_z')])
        self.K = None
        self.img_w = None
        self.scan = None
        self.scan_time = 0.0
        self.objects = {}                  # key -> dict(x, y, rad, label, source, t)

        self.scan_pub = self.create_publisher(LaserScan, '/fusion/scan', 10)
        self.obj_pub = self.create_publisher(String, '/fusion/objects', 10)
        self.mk_pub = self.create_publisher(MarkerArray, '/fusion/markers', 10)
        self.create_subscription(CameraInfo, g('camera_info_topic'), self._on_info, qos_profile_sensor_data)
        self.create_subscription(LaserScan, g('scan_topic'), self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, g('detections_topic'), self._on_dets, 10)
        self.create_timer(0.1, self._publish)   # 10 Hz output, also clears when nothing is seen
        self.get_logger().info(
            f"fusion: {g('detections_topic')} + {g('scan_topic')} -> /fusion/scan  "
            f"camera at ({g('cam_x')}, {g('cam_y')}, {g('cam_z')}) m, "
            f"pitch {math.degrees(g('cam_pitch')):.1f} deg, classes {g('classes')}")

    # ── inputs ──────────────────────────────────────────────────────────────
    def _on_info(self, m: CameraInfo):
        if m.k[0] > 0:
            self.K = (m.k[0], m.k[4], m.k[2], m.k[5])
            self.img_w = m.width

    def _on_scan(self, m: LaserScan):
        self.scan = m
        self.scan_time = time.time()

    def _intrinsics(self, img_w_guess=240):
        if self.K is not None:
            return self.K, self.img_w
        w = img_w_guess
        f = (w / 2.0) / math.tan(math.radians(self.g('hfov_deg')) / 2.0)
        return (f, f, w / 2.0, 160.0), w

    def _lidar_points(self):
        if self.scan is None or time.time() - self.scan_time > self.g('max_scan_age'):
            return np.zeros((0, 3))
        s = self.scan
        pts = G.scan_to_points(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)
        return pts + self.lidar_off

    # ── fusion ──────────────────────────────────────────────────────────────
    def _on_dets(self, msg: Detection2DArray):
        g = self.g
        K, _ = self._intrinsics()
        pts = self._lidar_points()
        now = time.time()
        for det in msg.detections:
            if not det.results:
                continue
            label = det.results[0].hypothesis.class_id
            score = det.results[0].hypothesis.score
            if label not in g('classes') or score < g('min_score'):
                continue
            cx, cy = det.bbox.center.position.x, det.bbox.center.position.y
            w, h = det.bbox.size_x, det.bbox.size_y
            box = (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)
            rad = self._radius(label)

            # where the box touches the floor (camera only) - also used to reject background
            gp = G.ground_point(cx, box[3], self.R_bc, self.t_bc, K, g('ground_max_range'))
            gp_d = math.hypot(*gp) if gp is not None else None
            surf, source = None, None
            if len(pts):
                idx = G.lidar_points_in_box(pts, self.R_bc, self.t_bc, K, box, g('box_margin_px'))
                sel = pts[idx]
                r = np.hypot(sel[:, 0], sel[:, 1])
                if gp_d is not None:
                    # LiDAR returns far BEHIND the object's floor contact are background seen
                    # through it (transparent bottle) or past it -> not the object
                    keep = r < gp_d + max(g('background_gap'), g('background_ratio') * gp_d)
                    sel, r = sel[keep], r[keep]
                if len(sel) >= g('min_lidar_points'):
                    near = np.percentile(r, g('lidar_near_percentile'))
                    front = sel[r <= near + 0.10]
                    surf, source = (float(np.median(front[:, 0])), float(np.median(front[:, 1]))), 'lidar'
            if surf is None and gp is not None:
                surf, source = gp, 'camera'
            if surf is None:
                continue
            # move from the seen surface to the object's centre (away from the robot)
            d = math.hypot(*surf)
            x, y = surf[0] + rad * surf[0] / d, surf[1] + rad * surf[1] / d
            key = det.id if det.id else f'{label}_{round(x, 1)}_{round(y, 1)}'
            self.objects[key] = dict(x=x, y=y, rad=rad, label=label, source=source, t=now,
                                     score=round(float(score), 2))

    def _radius(self, label):
        g = self.g
        try:
            r = self.get_parameter(f'radius_{label}').value
        except Exception:
            r = g('radius_default')
        if label == 'person':
            r += g('person_margin')
        return r

    # ── outputs ─────────────────────────────────────────────────────────────
    def _publish(self):
        g = self.g
        now = time.time()
        self.objects = {k: o for k, o in self.objects.items() if now - o['t'] < g('hold_time')}
        objs = list(self.objects.values())
        K, w = self._intrinsics()
        half = math.atan2(w / 2.0, K[0]) + math.radians(g('scan_margin_deg'))
        inc = math.radians(g('scan_increment_deg'))
        ranges = G.virtual_scan([(o['x'], o['y'], o['rad']) for o in objs], -half, half, inc)

        s = LaserScan()
        s.header.stamp = self.get_clock().now().to_msg()
        s.header.frame_id = g('base_frame')
        s.angle_min, s.angle_max, s.angle_increment = -half, -half + inc * (len(ranges) - 1), inc
        s.range_min, s.range_max = 0.05, float(g('scan_range_max'))
        s.ranges = [float(r) for r in ranges]
        self.scan_pub.publish(s)

        self.obj_pub.publish(String(data=json.dumps([
            dict(label=o['label'], x=round(o['x'], 3), y=round(o['y'], 3), radius=o['rad'],
                 distance=round(math.hypot(o['x'], o['y']), 3),
                 bearing_deg=round(math.degrees(math.atan2(o['y'], o['x'])), 1),
                 source=o['source'], score=o['score']) for o in objs])))

        ma = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)
        for i, o in enumerate(objs):
            col = COLORS.get(o['label'], (0.9, 0.9, 0.2))
            for k, typ in enumerate((Marker.CYLINDER, Marker.TEXT_VIEW_FACING)):
                m = Marker()
                m.header = s.header
                m.ns, m.id, m.type = 'fusion', 2 * i + k, typ
                m.pose.position.x, m.pose.position.y = o['x'], o['y']
                m.pose.orientation.w = 1.0
                m.color.r, m.color.g, m.color.b, m.color.a = (*col, 0.6 if k == 0 else 1.0)
                if typ == Marker.CYLINDER:
                    m.scale.x = m.scale.y = 2 * o['rad']
                    m.scale.z = 0.3
                    m.pose.position.z = 0.15
                else:
                    m.scale.z = 0.08
                    m.pose.position.z = 0.4
                    m.text = f"{o['label']} {math.hypot(o['x'], o['y']):.2f}m ({o['source']})"
                ma.markers.append(m)
        self.mk_pub.publish(ma)


def main():
    spin_node(FusionNode)


if __name__ == '__main__':
    main()
