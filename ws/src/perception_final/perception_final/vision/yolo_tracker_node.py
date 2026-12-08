#!/usr/bin/env python3
"""
yolo_tracker_node — [VISION] (from Week 10) YOLO + ByteTrack → vision_msgs/Detection2DArray

Two input modes:

  • webcam (image_topic = '')       read /dev/video<camera_index> with OpenCV;
                                    also publishes camera/image_raw + camera_info
  • topic  (image_topic = '/...')   subscribe to a ROS image topic, e.g. the robot
                                    camera after image_rotate_node:
                                      /camera/image_raw            sensor_msgs/Image
                                      /image_raw/compressed        sensor_msgs/CompressedImage
                                    (a topic ending in '/compressed' is decoded as JPEG)

Publishes:
  /detections         vision_msgs/Detection2DArray
                        results[0].hypothesis.class_id = class NAME ("person", "chair", ...)
                        id                             = track id ("" if not tracked yet)
  /detections/image   sensor_msgs/Image  annotated (boxes, track id, bearing) — only
                      rendered while someone subscribes, or with show_window
  (webcam mode only)  /camera/image_raw, /camera_info

Output matches what scan_detection_fusion/fuser_node expects.

Parameters:
  image_topic        ''              '' = webcam, otherwise the image topic to subscribe
  camera_info_topic  ''              topic mode: CameraInfo used for fx (bearing overlay)
  camera_index       0               webcam mode: /dev/videoN
  width, height      640, 480        webcam mode: requested capture size
  fps                30.0            webcam mode: capture rate
  model              yolov8n.pt      any Ultralytics model (downloaded on first use)
  conf               0.5             confidence threshold
  imgsz              640             inference size
  device             cpu             'cpu' or '0' for CUDA
  tracker            bytetrack.yaml  or botsort.yaml
  track              true            false = plain detection, no ids
  classes            []              keep only these class names (empty = all)
  hfov_deg           62.0            horizontal FOV if no camera_info is available
  frame_id           camera_link     webcam mode (topic mode keeps the image's frame_id)
  publish_raw        true            webcam mode: publish camera/image_raw
  show_window        false           also show an OpenCV window
"""
import math
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node

from perception_final.common.utils import spin_node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from ultralytics import YOLO

# Keep only the newest frame: if inference is slower than the camera, old frames
# are dropped instead of queueing up (which would make the output lag further and further).
LATEST_ONLY = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=1)


def color_for(track_id: int):
    """Stable distinct-ish BGR colour per track id."""
    h = (track_id * 47) % 180
    b, g, r = cv2.cvtColor(np.uint8([[[h, 200, 255]]]), cv2.COLOR_HSV2BGR)[0][0]
    return int(b), int(g), int(r)


class YoloTrackerNode(Node):

    def __init__(self):
        super().__init__('yolo_tracker_node')

        p = self.declare_parameter
        p('image_topic', '')
        p('camera_info_topic', '')
        p('camera_index', 0)
        p('width', 640)
        p('height', 480)
        p('fps', 30.0)
        p('model', 'yolov8n.pt')
        p('conf', 0.5)
        p('imgsz', 640)
        p('device', 'cpu')
        p('tracker', 'bytetrack.yaml')
        p('track', True)
        p('classes', [''])
        p('hfov_deg', 62.0)
        p('frame_id', 'camera_link')
        p('publish_raw', True)
        p('show_window', False)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.conf = float(g('conf'))
        self.imgsz = int(g('imgsz'))
        self.device = str(g('device'))
        self.tracker = str(g('tracker'))
        self.do_track = bool(g('track'))
        self.hfov_deg = float(g('hfov_deg'))
        self.frame_id = str(g('frame_id'))
        self.publish_raw = bool(g('publish_raw'))
        self.show_window = bool(g('show_window'))
        self.image_topic = str(g('image_topic'))

        # ── model ────────────────────────────────────────────────────────────
        self.model = YOLO(str(g('model')))
        self.names = self.model.names
        wanted = [c for c in g('classes') if c]
        self.class_ids = None
        if wanted:
            self.class_ids = [i for i, n in self.names.items() if n in wanted]
            unknown = set(wanted) - {self.names[i] for i in self.class_ids}
            if unknown:
                self.get_logger().warn(f'Unknown class names ignored: {sorted(unknown)}')

        # ── publishers ───────────────────────────────────────────────────────
        self.bridge = CvBridge()
        self.det_pub = self.create_publisher(Detection2DArray, 'detections', 10)
        self.vis_pub = self.create_publisher(Image, 'detections/image', 10)

        self._t_prev = time.time()
        self._fps = 0.0
        self.cap = None
        self.info_fx = None  # fx from a CameraInfo topic (topic mode)

        # ── input ────────────────────────────────────────────────────────────
        if self.image_topic:
            if self.image_topic.endswith('/compressed'):
                self.create_subscription(CompressedImage, self.image_topic,
                                         self._cb_compressed, LATEST_ONLY)
            else:
                self.create_subscription(Image, self.image_topic, self._cb_image, LATEST_ONLY)
            info_topic = str(g('camera_info_topic'))
            if info_topic:
                self.create_subscription(CameraInfo, info_topic, self._cb_info, LATEST_ONLY)
            src = f'topic {self.image_topic}' + (f' (+ {info_topic})' if info_topic else '')
        else:
            self._open_webcam(int(g('camera_index')), int(g('width')), int(g('height')),
                              float(g('fps')))
            src = f'/dev/video{int(g("camera_index"))} {self.img_w}x{self.img_h}'

        self.get_logger().info(
            f'yolo_tracker_node ready: source={src} model={g("model")} '
            f'device={self.device} track={self.do_track} ({self.tracker}) '
            f'conf={self.conf} classes={wanted or "all"}')

    # ── webcam mode ──────────────────────────────────────────────────────────
    def _open_webcam(self, idx, width, height, fps):
        self.cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # always process the newest frame
        if not self.cap.isOpened():
            raise RuntimeError(f'Cannot open /dev/video{idx}')
        self.img_w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.img_h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.info_pub = self.create_publisher(CameraInfo, 'camera_info', 10)
        self.raw_pub = self.create_publisher(Image, 'camera/image_raw', 10)
        self.camera_info = self._make_camera_info()
        self.create_timer(1.0 / max(fps, 1.0), self._tick_webcam)

    def _make_camera_info(self) -> CameraInfo:
        ci = CameraInfo()
        ci.header.frame_id = self.frame_id
        ci.width, ci.height = self.img_w, self.img_h
        cx, cy, f = self.img_w / 2.0, self.img_h / 2.0, self._fx(self.img_w)
        ci.distortion_model = 'plumb_bob'
        ci.d = [0.0] * 5
        ci.k = [f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0]
        ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        ci.p = [f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return ci

    def _tick_webcam(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('Camera read failed', throttle_duration_sec=2.0)
            return
        stamp = self.get_clock().now().to_msg()
        self._process(frame, stamp, self.frame_id)

        self.camera_info.header.stamp = stamp
        self.info_pub.publish(self.camera_info)
        if self.publish_raw:
            img = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            img.header.stamp, img.header.frame_id = stamp, self.frame_id
            self.raw_pub.publish(img)

    # ── topic mode ───────────────────────────────────────────────────────────
    def _cb_info(self, msg: CameraInfo):
        if msg.k[0] > 0:
            self.info_fx = msg.k[0]

    def _cb_image(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self._process(frame, msg.header.stamp, msg.header.frame_id or self.frame_id)

    def _cb_compressed(self, msg: CompressedImage):
        frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            self.get_logger().warn('JPEG decode failed', throttle_duration_sec=2.0)
            return
        self._process(frame, msg.header.stamp, msg.header.frame_id or self.frame_id)

    # ── common ───────────────────────────────────────────────────────────────
    def _fx(self, img_w: int) -> float:
        if self.info_fx is not None:
            return self.info_fx
        return (img_w / 2.0) / math.tan(math.radians(self.hfov_deg) / 2.0)

    def _process(self, frame, stamp, frame_id: str):
        img_w = frame.shape[1]
        fx = self._fx(img_w)

        kw = dict(conf=self.conf, imgsz=self.imgsz, device=self.device,
                  classes=self.class_ids, verbose=False)
        if self.do_track:
            res = self.model.track(frame, persist=True, tracker=self.tracker, **kw)[0]
        else:
            res = self.model.predict(frame, **kw)[0]

        arr = Detection2DArray()
        arr.header.stamp = stamp
        arr.header.frame_id = frame_id
        vis = frame.copy() if self.vis_pub.get_subscription_count() or self.show_window else None

        boxes = res.boxes
        ids = boxes.id.int().tolist() if boxes.id is not None else [None] * len(boxes)
        for xywh, cls, conf, tid in zip(boxes.xywh.tolist(), boxes.cls.int().tolist(),
                                        boxes.conf.tolist(), ids):
            cx, cy, w, h = xywh
            label = self.names[cls]

            det = Detection2D()
            det.header = arr.header
            det.id = '' if tid is None else str(tid)
            det.bbox.center.position.x = float(cx)
            det.bbox.center.position.y = float(cy)
            det.bbox.size_x = float(w)
            det.bbox.size_y = float(h)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = label
            hyp.hypothesis.score = float(conf)
            det.results.append(hyp)
            arr.detections.append(det)

            if vis is not None:
                # bearing: same convention as fuser_node (forward 0, left +, right -)
                bearing = math.degrees(math.atan2(img_w / 2.0 - cx, fx))
                col = color_for(tid) if tid is not None else (0, 255, 0)
                x1, y1 = int(cx - w / 2), int(cy - h / 2)
                cv2.rectangle(vis, (x1, y1), (int(cx + w / 2), int(cy + h / 2)), col, 2)
                tag = f'#{tid} ' if tid is not None else ''
                cv2.putText(vis, f'{tag}{label} {conf:.2f} {bearing:+.0f}deg',
                            (x1, max(y1 - 6, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)

        self.det_pub.publish(arr)

        now = time.time()
        self._fps = 0.9 * self._fps + 0.1 / max(now - self._t_prev, 1e-6)
        self._t_prev = now

        if vis is not None:
            cv2.putText(vis, f'{self._fps:.1f} FPS  {len(arr.detections)} obj', (8, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            if self.vis_pub.get_subscription_count():
                m = self.bridge.cv2_to_imgmsg(vis, encoding='bgr8')
                m.header = arr.header
                self.vis_pub.publish(m)
            if self.show_window:
                cv2.imshow('yolo_tracker', vis)
                if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
                    raise KeyboardInterrupt

        self.get_logger().info(
            f'{self._fps:.1f} FPS, {len(arr.detections)} det: ' +
            ', '.join(f'#{d.id or "-"} {d.results[0].hypothesis.class_id}'
                      for d in arr.detections),
            throttle_duration_sec=2.0)

    def destroy_node(self):
        if self.cap is not None:
            self.cap.release()
        if self.show_window:
            cv2.destroyAllWindows()
        super().destroy_node()


def main():
    spin_node(YoloTrackerNode)


if __name__ == '__main__':
    main()
