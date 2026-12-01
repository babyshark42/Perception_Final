#!/usr/bin/env python3
"""Save the LAST /map in a rosbag as a Nav2 map (pgm + yaml), like map_saver_cli.

Use when the live map_saver was forgotten or failed:
  python3 tools/map_from_bag.py bags/<bag_dir> maps/l_field
Thresholds match map_saver defaults (trinary): occupied >= 65, free <= 25 (0..100 scale).
"""
import os
import sys

import numpy as np
import rosbag2_py
from nav_msgs.msg import OccupancyGrid
from rclpy.serialization import deserialize_message


def main():
    bag, out = sys.argv[1], sys.argv[2]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/map']))
    last, stamp = None, None
    while r.has_next():
        _, data, ts = r.read_next()
        last, stamp = deserialize_message(data, OccupancyGrid), ts
    if last is None:
        sys.exit('no /map in this bag')
    info = last.info
    g = np.array(last.data, np.int16).reshape(info.height, info.width)
    img = np.full(g.shape, 205, np.uint8)        # unknown
    img[(g >= 0) & (g <= 25)] = 254              # free
    img[g >= 65] = 0                             # occupied
    img = img[::-1]                              # pgm row 0 = top = max y
    with open(out + '.pgm', 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (info.width, info.height))
        f.write(img.tobytes())
    o = info.origin.position
    with open(out + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(out)}.pgm\nmode: trinary\n'
                f'resolution: {info.resolution:.3f}\norigin: [{o.x:.4f}, {o.y:.4f}, 0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    print(f'{out}.pgm/.yaml  {info.width}x{info.height} @ {info.resolution:.3f} m, '
          f'origin ({o.x:.2f}, {o.y:.2f}), map stamp t={stamp * 1e-9:.0f}')


if __name__ == '__main__':
    main()
