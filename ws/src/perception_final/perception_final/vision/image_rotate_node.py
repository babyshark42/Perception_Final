#!/usr/bin/env python3
"""
image_rotate_node — [VISION] (from Week 10) take the robot's JPEG stream, rotate it, republish locally.

Why: raw /image_raw (rgb8 640x480 ≈ 0.9 MB/frame) saturates the robot's WiFi,
which makes the video stutter and also delays /scan, /odom and /tf.
Subscribing only to /image_raw/compressed keeps WiFi traffic ~10-20x lower;
decoding + rotating happen on the PC.

Subscribes:
  in_topic         /image_raw/compressed   sensor_msgs/CompressedImage (best effort)
  in_info_topic    /camera_info            sensor_msgs/CameraInfo (optional)
Publishes (local):
  out_topic        /camera/image_raw       sensor_msgs/Image (bgr8, rotated)
  out_info_topic   /camera/camera_info     sensor_msgs/CameraInfo (rotated K, swapped w/h)

Parameters:
  rotation  90    clockwise degrees: 0 | 90 | 180 | 270
  flip      ''    optional extra flip after rotation: '' | 'h' | 'v'
"""
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node

from perception_final.common.utils import spin_node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

ROT = {
    0: None,
    90: cv2.ROTATE_90_CLOCKWISE,
    180: cv2.ROTATE_180,
    270: cv2.ROTATE_90_COUNTERCLOCKWISE,
}


class ImageRotateNode(Node):

    def __init__(self):
        super().__init__('image_rotate_node')
        p = self.declare_parameter
        p('in_topic', '/image_raw/compressed')
        p('in_info_topic', '/camera_info')
        p('out_topic', '/camera/image_raw')
        p('out_info_topic', '/camera/camera_info')
        p('rotation', 90)
        p('flip', '')
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.rotation = int(g('rotation')) % 360
        if self.rotation not in ROT:
            raise ValueError('rotation must be 0, 90, 180 or 270')
        self.flip = str(g('flip'))

        self.bridge = CvBridge()
        self.img_pub = self.create_publisher(Image, g('out_topic'), 10)
        self.info_pub = self.create_publisher(CameraInfo, g('out_info_topic'), 10)
        self.create_subscription(CompressedImage, g('in_topic'), self._cb_img,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, g('in_info_topic'), self._cb_info,
                                 qos_profile_sensor_data)
        self.info_in = None

        self._n = 0
        self._t0 = time.time()
        self._lat = 0.0
        self.create_timer(2.0, self._report)
        self.get_logger().info(
            f'{g("in_topic")} -> rotate {self.rotation}° CW'
            f'{" + flip " + self.flip if self.flip else ""} -> {g("out_topic")}')

    def _cb_info(self, msg: CameraInfo):
        self.info_in = msg

    def _rotate(self, img):
        code = ROT[self.rotation]
        if code is not None:
            img = cv2.rotate(img, code)
        if self.flip == 'h':
            img = cv2.flip(img, 1)
        elif self.flip == 'v':
            img = cv2.flip(img, 0)
        return img

    def _rotated_info(self, w_in, h_in, header):
        """Rotate pinhole intrinsics to match the rotated image (no flip handling)."""
        ci = CameraInfo()
        ci.header = header
        src = self.info_in
        if src is not None and src.k[0] > 0:
            fx, fy, cx, cy = src.k[0], src.k[4], src.k[2], src.k[5]
        else:  # no calibration on robot: rough guess (≈62° hfov on the original width)
            fx = fy = w_in / 2.0 / np.tan(np.radians(31.0))
            cx, cy = w_in / 2.0, h_in / 2.0
        r = self.rotation
        if r == 90:      # (u,v) -> (h-1-v, u)
            fx, fy, cx, cy = fy, fx, (h_in - 1) - cy, cx
            w, h = h_in, w_in
        elif r == 270:   # (u,v) -> (v, w-1-u)
            fx, fy, cx, cy = fy, fx, cy, (w_in - 1) - cx
            w, h = h_in, w_in
        elif r == 180:
            cx, cy = (w_in - 1) - cx, (h_in - 1) - cy
            w, h = w_in, h_in
        else:
            w, h = w_in, h_in
        ci.width, ci.height = w, h
        ci.distortion_model = 'plumb_bob'
        ci.d = [0.0] * 5
        ci.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        ci.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return ci

    def _cb_img(self, msg: CompressedImage):
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            self.get_logger().warn('JPEG decode failed', throttle_duration_sec=2.0)
            return
        h_in, w_in = img.shape[:2]
        img = self._rotate(img)

        out = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
        out.header = msg.header
        self.img_pub.publish(out)
        self.info_pub.publish(self._rotated_info(w_in, h_in, msg.header))

        # latency = now - capture stamp (only meaningful if clocks are synced)
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._lat = now - stamp
        self._n += 1

    def _report(self):
        dt = time.time() - self._t0
        fps = self._n / dt if dt > 0 else 0.0
        if self._n == 0:
            self.get_logger().warn('No compressed frames received yet')
        else:
            self.get_logger().info(f'{fps:.1f} FPS in, stamp age {self._lat * 1000:.0f} ms')
        self._n, self._t0 = 0, time.time()


def main():
    spin_node(ImageRotateNode)


if __name__ == '__main__':
    main()
