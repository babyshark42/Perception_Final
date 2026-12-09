#!/usr/bin/env python3
"""bag_to_video.py — turn the camera images in a rosbag into an .mp4 (for the report / exam demo).

  python3 tools/bag_to_video.py bags/<SESSION>/<step>                      # /detections/image -> <step>.mp4
  python3 tools/bag_to_video.py bags/<SESSION>/<step> -t /camera/image_raw -o out.mp4 --speed 2

Reads sensor_msgs/Image or sensor_msgs/CompressedImage. The frame rate follows the recorded
timestamps (median gap), --speed > 1 plays faster. The time since the first frame is drawn
in the corner so a frame can be matched to run_XX.csv / the bag.
"""
import argparse
import os

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def to_bgr(msg, mtype):
    if mtype.endswith('CompressedImage'):
        return cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
    if msg.encoding == 'rgb8':
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    return img[:, :, :3].copy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('-t', '--topic', default='/detections/image')
    ap.add_argument('-o', '--out')
    ap.add_argument('--speed', type=float, default=1.0)
    a = ap.parse_args()
    out = a.out or os.path.normpath(a.bag) + '.mp4'

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    if a.topic not in types:
        raise SystemExit(f'{a.topic} not in the bag; image topics: '
                         f'{[n for n, t in types.items() if "Image" in t] or "none"}')
    r.set_filter(rosbag2_py.StorageFilter(topics=[a.topic]))
    mtype = types[a.topic]
    frames = []
    while r.has_next():
        _, data, t = r.read_next()
        frames.append((t, deserialize_message(data, get_message(mtype))))
    if not frames:
        raise SystemExit(f'no messages on {a.topic}')
    # average rate over the whole bag (frames / duration): the median gap is the camera's
    # 30 fps, but dropped frames make the real rate lower -> the video would play too fast
    dur_s = (frames[-1][0] - frames[0][0]) * 1e-9
    fps = max(1.0, min(60.0, a.speed * (len(frames) - 1) / dur_s)) if dur_s > 0 else 10.0

    t0, writer = frames[0][0], None
    for t, m in frames:
        img = to_bgr(m, mtype)
        if writer is None:
            writer = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), fps, (img.shape[1], img.shape[0]))
        cv2.putText(img, f'{(t - t0) * 1e-9:6.1f} s', (5, img.shape[0] - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
        writer.write(img)
    writer.release()
    dur = (frames[-1][0] - t0) * 1e-9
    print(f'{out}: {len(frames)} frames, {dur:.1f} s recorded, {fps:.1f} fps (speed x{a.speed})')


if __name__ == '__main__':
    main()
