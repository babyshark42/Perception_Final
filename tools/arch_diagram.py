#!/usr/bin/env python3
"""System-architecture diagram in the course card style.

One card per node: file, /node_name, then Publishers / Subscribers / Service servers /
Service clients / Action servers / Action clients ("name : type"). Arrows run at right
angles from a publisher row to every matching subscriber row (topic = green,
service = orange, action = orange dashed). Edges are matched by name automatically.

Output: docs/architecture/system_architecture.svg (+ .png via headless Chrome).
Interfaces are copied from the node source (fusion run: relay:=true, use_pid:=true).
"""
import subprocess
from pathlib import Path
from xml.sax.saxutils import escape

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'docs/architecture/system_architecture'

# ---- nodes: (id, file, node names, column, pubs, subs, srv_servers, srv_clients, act_servers, act_clients)
ROBOT, PC = 'robot', 'pc'
NODES = [
    dict(id='tb3', file='turtlebot3_bringup (robot)', name='/turtlebot3_node, /robot_state_publisher', col=0, where=ROBOT,
         pub=[('/odom', 'nav_msgs/Odometry'), ('/imu', 'sensor_msgs/Imu'), ('/tf, /tf_static', 'tf2_msgs/TFMessage')],
         sub=[('/cmd_vel', 'geometry_msgs/Twist')],
         srv=[('/motor_power', 'std_srvs/SetBool')]),
    dict(id='lds', file='hls_lfcd_lds_driver (robot)', name='/hlds_laser_publisher', col=0, where=ROBOT,
         pub=[('/scan', 'sensor_msgs/LaserScan')]),
    dict(id='cam', file='v4l2_camera (robot)', name='/v4l2_camera', col=0, where=ROBOT,
         pub=[('/image_raw/compressed', 'sensor_msgs/CompressedImage'), ('/camera_info', 'sensor_msgs/CameraInfo')]),

    dict(id='relay', file='robot_relay_node.py', name='/robot_relay', col=1,
         pub=[('/odom_pc', 'nav_msgs/Odometry'), ('/tf_pc', 'tf2_msgs/TFMessage'), ('/tf_static_pc', 'tf2_msgs/TFMessage')],
         sub=[('/odom', 'nav_msgs/Odometry'), ('/tf, /tf_static', 'tf2_msgs/TFMessage')]),
    dict(id='scanfix', file='scan_fix_node.py', name='/scan_fix_node', col=1,
         pub=[('/scan_fixed', 'sensor_msgs/LaserScan')],
         sub=[('/scan', 'sensor_msgs/LaserScan')]),
    dict(id='rot', file='image_rotate_node.py', name='/image_rotate_node', col=1,
         pub=[('/camera/image_raw', 'sensor_msgs/Image'), ('/camera/camera_info', 'sensor_msgs/CameraInfo')],
         sub=[('/image_raw/compressed', 'sensor_msgs/CompressedImage'), ('/camera_info', 'sensor_msgs/CameraInfo')]),

    dict(id='ekf', file='ekf_node.py', name='/ekf_node', col=2,
         pub=[('/ekf/odom', 'nav_msgs/Odometry')],
         sub=[('/odom_pc', 'nav_msgs/Odometry'), ('/imu', 'sensor_msgs/Imu')]),
    dict(id='yolo', file='yolo_tracker_node.py', name='/yolo_tracker_node', col=2,
         pub=[('/detections', 'vision_msgs/Detection2DArray'), ('/detections/image', 'sensor_msgs/Image')],
         sub=[('/camera/image_raw', 'sensor_msgs/Image'), ('/camera/camera_info', 'sensor_msgs/CameraInfo')]),

    dict(id='runner', file='experiment_runner_node.py', name='/experiment_runner', col=3,
         pub=[('/initialpose', 'geometry_msgs/PoseWithCovarianceStamped'), ('/experiment/cue', 'std_msgs/Bool')],
         sub=[('/scan_fixed', 'sensor_msgs/LaserScan'), ('/cmd_vel', 'geometry_msgs/Twist'), ('/odom_pc', 'nav_msgs/Odometry')],
         cli=[('/controller_server/get_parameters', 'rcl_interfaces/GetParameters')],
         acli=[('navigate_to_pose', 'nav2_msgs/NavigateToPose')]),
    dict(id='fusion', file='fusion_node.py', name='/fusion_node', col=3, hl=True,
         pub=[('/fusion/scan', 'sensor_msgs/LaserScan'), ('/fusion/objects', 'std_msgs/String'),
              ('/fusion/markers', 'visualization_msgs/MarkerArray')],
         sub=[('/detections', 'vision_msgs/Detection2DArray'), ('/scan_fixed', 'sensor_msgs/LaserScan'),
              ('/camera/camera_info', 'sensor_msgs/CameraInfo')]),
    dict(id='view', file='fusion_view_node.py', name='/fusion_view_node', col=3,
         pub=[('/fusion/debug_image', 'sensor_msgs/Image')],
         sub=[('/camera/image_raw', 'sensor_msgs/Image'), ('/camera/camera_info', 'sensor_msgs/CameraInfo'),
              ('/scan_fixed', 'sensor_msgs/LaserScan'), ('/detections', 'vision_msgs/Detection2DArray'),
              ('/fusion/objects', 'std_msgs/String')]),

    dict(id='nav2', file='Nav2 (nav2_bringup, MPPI)', name='15 nodes: /bt_navigator, /controller_server, /amcl, ...', col=4,
         pub=[('/cmd_vel_auto', 'geometry_msgs/Twist'), ('/plan', 'nav_msgs/Path'), ('/map', 'nav_msgs/OccupancyGrid')],
         sub=[('/scan_fixed', 'sensor_msgs/LaserScan'), ('/fusion/scan', 'sensor_msgs/LaserScan'),
              ('/odom_pc', 'nav_msgs/Odometry'), ('/tf_pc', 'tf2_msgs/TFMessage'), ('/tf_static_pc', 'tf2_msgs/TFMessage'),
              ('/initialpose', 'geometry_msgs/PoseWithCovarianceStamped')],
         srv=[('/controller_server/get_parameters', 'rcl_interfaces/GetParameters')],
         asrv=[('navigate_to_pose', 'nav2_msgs/NavigateToPose')]),

    dict(id='pid', file='drive_controller_node.py', name='/drive_controller', col=5,
         pub=[('/cmd_vel', 'geometry_msgs/Twist'), ('/drive_controller/debug', 'std_msgs/Float64MultiArray')],
         sub=[('/cmd_vel_auto', 'geometry_msgs/Twist'), ('/cmd_vel_manual', 'geometry_msgs/Twist'),
              ('/ekf/odom', 'nav_msgs/Odometry')]),
]
# vertical order inside each column (top to bottom)
ORDER = {0: ['tb3', 'lds', 'cam'], 1: ['relay', 'scanfix', 'rot'], 2: ['ekf', 'yolo'],
         3: ['runner', 'fusion', 'view'], 4: ['nav2'], 5: ['pid']}

# ---- geometry
FS, LH = 13, 17                      # font size, line height
CARD_W, PAD, GAP_Y = 372, 12, 30     # card width, inner padding, vertical gap between cards
GAP_X, TRACK = 120, 8                # gap between columns, spacing of parallel wires
TOP, LEFT = 70, 40
C_TOPIC, C_SRV, C_ACT = '#16805a', '#c0560a', '#a0460a'
C_HEAD = {'pub': C_TOPIC, 'sub': '#2160a8', 'srv': '#2160a8', 'cli': '#2160a8', 'asrv': C_SRV, 'acli': C_SRV}
TITLE = {'pub': 'Publishers', 'sub': 'Subscribers', 'srv': 'Service servers', 'cli': 'Service clients',
         'asrv': 'Action servers', 'acli': 'Action clients'}
GROUPS = [('pub', 'sub'), ('srv', 'cli'), ('asrv', 'acli')]
FONT = "'Latin Modern Roman','CMU Serif','DejaVu Serif',serif"


def layout():
    """Place cards; record the y of every interface row (port)."""
    ports = {}                         # (node, kind, name) -> (x_left, x_right, y)
    cards = {}
    col_x = {c: LEFT + c * (CARD_W + GAP_X) for c in ORDER}
    height = {}
    for n in NODES:
        y = PAD + LH * 2 + 8           # title + node name
        rows = []
        for gi, group in enumerate(GROUPS):
            y += 6
            for kind in group:
                y += LH
                items = n.get(kind, [])
                rows.append(('head', (kind, not items), y))
                for name, typ in items:
                    y += LH
                    rows.append(('item', (kind, name, typ), y))
            y += 6
            if gi < 2:
                rows.append(('sep', None, y))
        n['rows'], height[n['id']] = rows, y + PAD
    # columns: centre each column vertically on the tallest one
    col_h = {c: sum(height[i] for i in ids) + GAP_Y * (len(ids) - 1) for c, ids in ORDER.items()}
    tallest = max(col_h.values())
    by_id = {n['id']: n for n in NODES}
    for c, ids in ORDER.items():
        y = TOP + (tallest - col_h[c]) / 2
        for i in ids:
            n = by_id[i]
            cards[i] = (col_x[c], y, CARD_W, height[i])
            for kind_tag, info, ry in n['rows']:
                if kind_tag == 'item' and info[1]:
                    ports[(i, info[0], info[1])] = (col_x[c], col_x[c] + CARD_W, y + ry - 4)
            y += height[i] + GAP_Y
    return cards, ports, TOP + tallest


def edges():
    """Match publishers to subscribers, servers to clients (by exact name)."""
    out = []
    for a in NODES:
        for name, _ in a.get('pub', []):
            for b in NODES:
                if b is not a and any(s == name for s, _ in b.get('sub', [])):
                    out.append((a['id'], 'pub', b['id'], 'sub', name, 'topic'))
        for name, _ in a.get('cli', []):
            for b in NODES:
                if any(s == name for s, _ in b.get('srv', [])):
                    out.append((a['id'], 'cli', b['id'], 'srv', name, 'service'))
        for name, _ in a.get('acli', []):
            for b in NODES:
                if any(s == name for s, _ in b.get('asrv', [])):
                    out.append((a['id'], 'acli', b['id'], 'asrv', name, 'action'))
    return out


def route(cards, ports, bottom):
    """Orthogonal wires. Source exits right, target enters left.
    Next column: one vertical in the gap. Otherwise: down/up to a horizontal lane
    above or below all cards, then a vertical in the gap left of the target."""
    col = {n['id']: n['col'] for n in NODES}
    gap_tracks, lane_tracks = {}, {}
    paths = []

    def track(gap, key):
        t = gap_tracks.setdefault(gap, {})
        if key not in t:
            t[key] = len(t)
        return t[key]

    def lane(side, key):
        t = lane_tracks.setdefault(side, {})
        if key not in t:
            t[key] = len(t)
        return t[key]

    for s, sk, t, tk, name, kind in edges():
        xs0, xs1, ys = ports[(s, sk, name)]
        xt0, xt1, yt = ports[(t, tk, name)]
        cs, ct = col[s], col[t]
        key = (s, name)

        def gx(gap, k):               # x of a vertical track in the gap right of column `gap`
            base = LEFT + gap * (CARD_W + GAP_X) + CARD_W + 18
            return base + track(gap, k) * TRACK

        if ct == cs + 1:
            x = gx(cs, key)
            pts = [(xs1, ys), (x, ys), (x, yt), (xt0, yt)]
        else:
            side = 'top' if (ys + yt) / 2 < (TOP + bottom) / 2 and cs < ct else 'bottom'
            ly = (TOP - 62 - lane(side, key) * TRACK) if side == 'top' else (bottom + 32 + lane(side, key) * TRACK)
            x1 = gx(cs, key)
            x2 = gx(ct - 1, (t, name, 'in')) if ct >= 1 else LEFT - 18
            pts = [(xs1, ys), (x1, ys), (x1, ly), (x2, ly), (x2, yt), (xt0, yt)]
        paths.append((pts, kind))
    lanes_bottom = len(lane_tracks.get('bottom', {}))
    lanes_top = len(lane_tracks.get('top', {}))
    return paths, lanes_top, lanes_bottom


def svg():
    cards, ports, bottom = layout()
    paths, n_top, n_bot = route(cards, ports, bottom)
    top_extra = n_top * TRACK + 70
    W = LEFT * 2 + 6 * CARD_W + 5 * GAP_X
    H = bottom + 50 + n_bot * TRACK + 60
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H + top_extra}" '
         f'viewBox="0 {-top_extra} {W} {H + top_extra}" font-family="{FONT}" font-size="{FS}">',
         '<defs>'
         + ''.join(f'<marker id="a{k}" markerWidth="9" markerHeight="7" refX="8" refY="3.5" orient="auto">'
                   f'<path d="M0,0 L9,3.5 L0,7 z" fill="{c}"/></marker>'
                   for k, c in (('topic', C_TOPIC), ('service', C_SRV), ('action', C_ACT)))
         + '</defs>',
         f'<rect x="0" y="{-top_extra}" width="{W}" height="{H + top_extra}" fill="white"/>']
    # machine backgrounds
    rx = LEFT - 26
    o.append(f'<rect x="{rx}" y="{TOP - 50}" width="{CARD_W + 52}" height="{bottom - TOP + 70}" rx="14" '
             f'fill="#f1f1f1" stroke="#aaa" stroke-dasharray="6 4"/>')
    o.append(f'<text x="{rx + 12}" y="{TOP - 30}" font-size="16" font-weight="bold" fill="#555">ROBOT (Raspberry Pi 4 + OpenCR)</text>')
    px = LEFT + CARD_W + 40
    o.append(f'<rect x="{px}" y="{TOP - 50}" width="{W - px - 14}" height="{bottom - TOP + 70}" rx="14" '
             f'fill="none" stroke="#aaa" stroke-dasharray="6 4"/>')
    o.append(f'<text x="{px + 12}" y="{TOP - 30}" font-size="16" font-weight="bold" fill="#555">PC (ROS 2 Humble) — WiFi, FastDDS unicast</text>')
    o.append(f'<text x="{W / 2}" y="{-top_extra + 34}" font-size="24" font-weight="bold" text-anchor="middle">'
             'System architecture: Camera-LiDAR fusion navigation (package perception_final)</text>')
    # wires below cards
    for pts, kind in paths:
        c = {'topic': C_TOPIC, 'service': C_SRV, 'action': C_ACT}[kind]
        d = ' '.join(f'{x:.1f},{y:.1f}' for x, y in pts)
        dash = ' stroke-dasharray="7 4"' if kind == 'action' else ''
        o.append(f'<polyline points="{d}" fill="none" stroke="{c}" stroke-width="1.6"{dash} marker-end="url(#a{kind})"/>')
    # cards
    by_id = {n['id']: n for n in NODES}
    for i, (x, y, w, h) in cards.items():
        n = by_id[i]
        hl = n.get('hl')
        o.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="{"#fff4ec" if hl else "white"}" '
                 f'stroke="{"#f47230" if hl else "#222"}" stroke-width="{3 if hl else 1.8}"/>')
        o.append(f'<text x="{x + PAD + 6}" y="{y + PAD + 14}" font-size="15" font-weight="bold">{escape(n["file"])}</text>')
        o.append(f'<text x="{x + PAD + 6}" y="{y + PAD + 14 + LH}" fill="#777" font-size="12">{escape(n["name"])}</text>')
        o.append(f'<line x1="{x + PAD}" x2="{x + w - PAD}" y1="{y + PAD + LH * 2 + 6}" y2="{y + PAD + LH * 2 + 6}" stroke="#999"/>')
        for tag, info, ry in n['rows']:
            if tag == 'head':
                kind, empty = info
                dash = '<tspan fill="#999" font-weight="normal">   –</tspan>' if empty else ''
                o.append(f'<text x="{x + PAD + 6}" y="{y + ry}" font-weight="bold" fill="{C_HEAD[kind]}">{TITLE[kind]}{dash}</text>')
            elif tag == 'sep':
                o.append(f'<line x1="{x + PAD}" x2="{x + w - PAD}" y1="{y + ry}" y2="{y + ry}" stroke="#bbb"/>')
            else:
                kind, name, typ = info
                txt, fill = f'{escape(name)} : {escape(typ)}', '#222'
                avail = w - PAD * 2 - 22
                fit = f' textLength="{avail}" lengthAdjust="spacingAndGlyphs"' if len(name + typ) * 0.58 * FS > avail else ''
                o.append(f'<text x="{x + PAD + 20}" y="{y + ry}" fill="{fill}" font-size="{FS}"{fit}>{txt}</text>')
    # legend
    ly = H - 30
    o.append(f'<text x="{LEFT}" y="{ly}" font-size="14">'
             f'<tspan fill="{C_TOPIC}" font-weight="bold">━━▶ topic</tspan>   '
             f'<tspan fill="{C_SRV}" font-weight="bold">━━▶ service</tspan>   '
             f'<tspan fill="{C_ACT}" font-weight="bold">╍╍▶ action</tspan>   '
             '<tspan fill="#f47230" font-weight="bold">▭ orange card = fusion (core of this work)</tspan>   '
             'Run: navigation.launch.py fusion:=true relay:=true + fusion.launch.py + experiment_runner'
             '</text>')
    o.append('</svg>')
    return '\n'.join(o), W, H + top_extra


def main():
    text, w, h = svg()
    OUT.with_suffix('.svg').write_text(text)
    # PNG via headless Chrome (2x for print quality)
    html = OUT.with_suffix('.render.html')
    html.write_text(f'<html><body style="margin:0">{text}</body></html>')
    subprocess.run(['google-chrome', '--headless', '--disable-gpu', '--hide-scrollbars',
                    f'--window-size={int(w)},{int(h)}', '--force-device-scale-factor=2',
                    f'--screenshot={OUT.with_suffix(".png")}', html.as_uri()],
                   check=True, capture_output=True, timeout=90)
    html.unlink()
    print(f'{OUT}.svg / .png  ({int(w)}x{int(h)}), {len(edges())} wires')


if __name__ == '__main__':
    main()
