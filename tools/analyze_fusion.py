#!/usr/bin/env python3
"""analyze_fusion.py — fusion assignment: what the fusion saw, and how close the robot got.

  python3 tools/analyze_fusion.py bags/fusion_20261208_1442 [--bottle X,Y]
  --bottle  measured bottle position in map (8 Dec: x = 1.20 m measured with tape; y from the
            camera bearings, which are consistent even when the camera RANGE is off)

For every bag (one per step):
  robot pose in map   = map->odom (AMCL) * odom->base_footprint (robot), from /tf_pc (relay)
  runs                = split where the robot is carried back to the start (jump > 1 m)
  fusion objects      = /fusion/objects (base_link) -> map, per label and source (lidar/camera)
The bottle position in map = median of all 'bottle' fusion objects of the fusion bottle step
(the bottle was not moved between steps 1 and 2). For every bottle run: closest approach of
the robot centre to that point, minus robot radius (0.105 m) and bottle radius (0.04 m).
Writes <session>/fusion_analysis.csv and prints a summary.
"""
import csv
import json
import math
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from vision_msgs.msg import Detection2DArray

ROBOT_R, BOTTLE_R = 0.105, 0.04


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('', ''))
    m2o, o2b, objs, dets = [], [], [], []
    while r.has_next():
        topic, data, t = r.read_next()
        t *= 1e-9
        if topic == '/tf_pc':
            for tr in deserialize_message(data, TFMessage).transforms:
                v = (t, tr.transform.translation.x, tr.transform.translation.y, yaw_q(tr.transform.rotation))
                if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                    m2o.append(v)
                elif tr.header.frame_id == 'odom' and tr.child_frame_id == 'base_footprint':
                    o2b.append(v)
        elif topic == '/fusion/objects':
            objs.append((t, json.loads(deserialize_message(data, String).data)))
        elif topic == '/detections':
            m = deserialize_message(data, Detection2DArray)
            dets.append((t, [d.results[0].hypothesis.class_id for d in m.detections if d.results]))
    return np.array(m2o), np.array(o2b), objs, dets


def compose(a, b):
    x, y, th = a
    return (x + b[0] * math.cos(th) - b[1] * math.sin(th), y + b[0] * math.sin(th) + b[1] * math.cos(th), th + b[2])


def pose_at(m2o, o2b, t):
    i = min(np.searchsorted(m2o[:, 0], t), len(m2o) - 1)
    j = min(np.searchsorted(o2b[:, 0], t), len(o2b) - 1)
    return compose(m2o[i, 1:], o2b[j, 1:])


def main():
    sess = sys.argv[1].rstrip('/')
    given = None
    if '--bottle' in sys.argv:
        given = np.array([float(v) for v in sys.argv[sys.argv.index('--bottle') + 1].split(',')])
    bags = sorted(d for d in os.listdir(sess) if os.path.isdir(os.path.join(sess, d)))
    data = {b: read(os.path.join(sess, b)) for b in bags}
    # bottle position from the fusion bottle step
    bottle = None
    for b in bags:
        if 'fusion' in b and 'bottle' in b:
            m2o, o2b, objs, _ = data[b]
            pts = [compose(pose_at(m2o, o2b, t), (o['x'], o['y'], 0))[:2]
                   for t, ol in objs for o in ol if o['label'] == 'bottle']
            if pts:
                bottle = np.median(np.array(pts), axis=0)
                print(f'bottle in map (median of {len(pts)} fusion estimates): '
                      f'({bottle[0]:.2f}, {bottle[1]:.2f})')
    if given is not None:
        print(f'bottle position USED (measured): ({given[0]:.2f}, {given[1]:.2f})')
        bottle = given
    rows = []
    for b in bags:
        m2o, o2b, objs, dets = data[b]
        if len(m2o) == 0 or len(o2b) == 0:
            print(b, 'no TF'); continue
        ts = o2b[:, 0][::5]
        P = np.array([pose_at(m2o, o2b, t)[:2] for t in ts])
        # split runs: robot near start (x<0.3, |y|<0.3) and then far away again
        at_start = (np.abs(P[:, 0]) < 0.35) & (np.abs(P[:, 1]) < 0.35)
        runs, cur = [], None
        for k in range(len(ts)):
            if not at_start[k] and cur is None:
                cur = [k]
            if at_start[k] and cur is not None:
                if k - cur[0] > 20:
                    runs.append((cur[0], k))
                cur = None
        if cur is not None and len(ts) - cur[0] > 20:
            runs.append((cur[0], len(ts) - 1))
        n_det = sum(len(d) for _, d in dets)
        labels = {}
        for _, ol in objs:
            for o in ol:
                labels.setdefault((o['label'], o['source']), 0)
                labels[(o['label'], o['source'])] += 1
        print(f'\n== {b}: {len(runs)} runs found, YOLO detections {n_det} '
              f'({len(dets) / max(1e-9, dets[-1][0] - dets[0][0]) if len(dets) > 1 else 0:.1f} msgs/s), '
              f'fusion objects {labels}')
        for n, (k0, k1) in enumerate(runs, 1):
            seg = P[k0:k1 + 1]
            row = dict(step=b, run=n, t_start=round(ts[k0] - ts[0], 1), duration=round(ts[k1] - ts[k0], 1),
                       end_x=round(seg[-1, 0], 2), end_y=round(seg[-1, 1], 2))
            if bottle is not None and 'bottle' in b:
                d = np.hypot(seg[:, 0] - bottle[0], seg[:, 1] - bottle[1])
                row['min_centre_dist'] = round(float(d.min()), 3)
                row['clearance'] = round(float(d.min()) - ROBOT_R - BOTTLE_R, 3)
                kk = k0 + int(np.argmin(d))
                row['lat_at_bottle'] = round(float(seg[int(np.argmin(d)), 0] - bottle[0]), 3)
            # fusion objects during this run
            fo = [(o['label'], o['source']) for t, ol in objs if ts[k0] <= t <= ts[k1] for o in ol]
            row['fusion_bottle_msgs'] = sum(1 for l, _ in fo if l == 'bottle')
            row['fusion_person_msgs'] = sum(1 for l, _ in fo if l == 'person')
            row['bottle_src_camera'] = sum(1 for l, s in fo if l == 'bottle' and s == 'camera')
            row['bottle_src_lidar'] = sum(1 for l, s in fo if l == 'bottle' and s == 'lidar')
            rows.append(row)
            print('  ' + '  '.join(f'{k}={v}' for k, v in row.items() if k != 'step'))
    out = os.path.join(sess.replace('bags', 'results'), 'fusion_analysis.csv')
    keys = sorted({k for r in rows for k in r}, key=lambda k: list(rows[0].keys()).index(k) if k in rows[0] else 99)
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    print('\n->', out)


if __name__ == '__main__':
    main()
