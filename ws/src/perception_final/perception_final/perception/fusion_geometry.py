"""fusion_geometry — [PERCEPTION] the maths of camera-LiDAR fusion, no ROS (unit-testable).

Frames
  base   robot frame (base_link): x forward, y left, z up, z = 0 at the floor
         (base_footprint and base_link coincide in x/y on the burger; z offset is passed in)
  cam    camera OPTICAL frame: z forward, x right, y down (ROS convention)

A rigid transform is given as (R, t): p_base = R @ p_cam + t   (R 3x3, t 3-vector)

Two ways to locate an object detected by YOLO (bounding box in pixels):

1. LiDAR inside the box  ->  lidar_points_in_box()
   Every LiDAR point is transformed into the camera frame and projected with the pinhole
   model u = fx*x/z + cx, v = fy*y/z + cy. Points whose pixel falls inside the box (and in
   front of the camera) belong to the object. The object's distance is a low percentile of
   their ranges (the front surface, robust to a few background points).

2. No LiDAR return (transparent bottle, object lower than the scan plane) -> ground_point()
   The bottom-centre pixel of the box is where the object touches the floor. Its viewing ray
   d_cam = [(u-cx)/fx, (v-cy)/fy, 1] is rotated into the base frame and intersected with the
   floor z = 0:  p = c + s*d,  s = -c_z / d_z   (only if the ray points down, d_z < 0).
   Accuracy depends on the camera height h and pitch. With h = 0.20 m, a 1 deg pitch error
   gives ~8 cm range error at 1 m and ~30 cm at 2 m (the ray meets the floor at a shallow
   angle), so ground-plane ranging is only trusted up to max_range (default 2 m).
"""
import math

import numpy as np


def scan_to_points(ranges, angle_min, angle_inc, range_min, range_max):
    """LaserScan -> Nx3 points in the scan frame (z = 0), invalid ranges dropped."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > range_min) & (r < range_max)
    return np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum())], axis=1)


def transform(points, R, t):
    """Apply p' = R p + t to Nx3 points."""
    return points @ np.asarray(R).T + np.asarray(t)


def invert(R, t):
    R = np.asarray(R)
    return R.T, -R.T @ np.asarray(t)


def project(points_cam, fx, fy, cx, cy):
    """Pinhole projection of Nx3 optical-frame points -> (u, v, z)."""
    z = points_cam[:, 2]
    with np.errstate(divide='ignore', invalid='ignore'):
        u = fx * points_cam[:, 0] / z + cx
        v = fy * points_cam[:, 1] / z + cy
    return u, v, z


def lidar_points_in_box(points_base, R_bc, t_bc, K, box, margin_px=3, min_z=0.05):
    """Indices of base-frame LiDAR points whose projection falls inside box=(x1,y1,x2,y2).

    R_bc, t_bc: camera -> base transform. K = (fx, fy, cx, cy).
    The 2D LiDAR is a single horizontal plane, so the points form a horizontal line
    across the image; only the box's horizontal extent really matters, the vertical test
    just has to accept that line (use a generous margin vertically if the mount is unsure).
    """
    R_cb, t_cb = invert(R_bc, t_bc)
    pc = transform(points_base, R_cb, t_cb)
    u, v, z = project(pc, *K)
    x1, y1, x2, y2 = box
    m = margin_px
    inside = (z > min_z) & (u >= x1 - m) & (u <= x2 + m) & (v >= y1 - m) & (v <= y2 + m)
    return np.nonzero(inside)[0]


def ground_point(u, v, R_bc, t_bc, K, max_range=3.0):
    """Floor point (x, y) in the base frame seen at pixel (u, v), or None.

    None when the ray does not hit the floor in front of the robot within max_range.
    """
    fx, fy, cx, cy = K
    d_cam = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    d = np.asarray(R_bc) @ d_cam
    c = np.asarray(t_bc, dtype=float)
    if d[2] >= -1e-6:            # ray goes up or parallel: never reaches the floor
        return None
    s = -c[2] / d[2]
    p = c + s * d
    if p[0] <= 0 or math.hypot(p[0], p[1]) > max_range:
        return None
    return float(p[0]), float(p[1])


def rpy_to_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


# camera_link (x fwd, y left, z up) -> optical (z fwd, x right, y down)
R_LINK_OPTICAL = np.array([[0.0, 0.0, 1.0],
                           [-1.0, 0.0, 0.0],
                           [0.0, -1.0, 0.0]])


def camera_to_base(cam_x, cam_y, cam_z, cam_roll, cam_pitch, cam_yaw):
    """(R, t) optical frame -> base frame from the physical mount of camera_link.

    cam_z is the lens height above the FLOOR; pitch > 0 = camera looks down (ROS: +pitch
    rotates x toward -z).
    """
    R_link = rpy_to_matrix(cam_roll, cam_pitch, cam_yaw)
    return R_link @ R_LINK_OPTICAL, np.array([cam_x, cam_y, cam_z])


def virtual_scan(objects, angle_min, angle_max, angle_inc):
    """Build LaserScan ranges (inf = free) from objects [(x, y, radius), ...] in the base frame.

    Each object blocks the bearings it covers, at the distance of its near surface.
    inf in the camera's field of view lets Nav2 CLEAR old marks there (inf_is_valid).
    """
    n = int(round((angle_max - angle_min) / angle_inc)) + 1
    ranges = np.full(n, np.inf)
    for x, y, rad in objects:
        d = math.hypot(x, y)
        if d <= rad + 0.05:
            near = 0.12
            half = math.pi / 2
        else:
            near = d - rad
            half = math.asin(min(1.0, rad / d))
        b = math.atan2(y, x)
        i0 = int(math.floor((b - half - angle_min) / angle_inc))
        i1 = int(math.ceil((b + half - angle_min) / angle_inc))
        i0, i1 = max(i0, 0), min(i1, n - 1)
        if i0 <= i1:
            ranges[i0:i1 + 1] = np.minimum(ranges[i0:i1 + 1], near)
    return ranges
