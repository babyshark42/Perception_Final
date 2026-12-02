#!/usr/bin/env python3
"""concept_figs.py — explanatory figures for the report (system diagram, DWA vs MPPI idea).
  python3 -s tools/concept_figs.py   -> report/figures/system.png, dwa_vs_mppi.png
"""
import math
import os
import random

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyBboxPatch, Circle, Rectangle  # noqa: E402

OUT = os.path.expanduser('~/Perception_Final/report/figures')


def box(ax, x, y, w, h, text, fc):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.02', fc=fc, ec='#333', lw=1))
    ax.text(x + w / 2, y + h / 2, text, ha='center', va='center', fontsize=9)


def arrow(ax, x1, y1, x2, y2, label=''):
    ax.annotate('', xy=(x2, y2), xytext=(x1, y1), arrowprops=dict(arrowstyle='->', lw=1.2, color='#333'))
    if label:
        ax.text((x1 + x2) / 2, (y1 + y2) / 2 + 0.12, label, ha='center', fontsize=7.5, color='#444')


def system():
    fig, ax = plt.subplots(figsize=(11, 5))
    ax.set_xlim(0, 11)
    ax.set_ylim(0, 5)
    ax.axis('off')
    R, L, N, C, E = '#f4cccc', '#d9ead3', '#cfe2f3', '#fff2cc', '#e6e6e6'
    box(ax, 0.2, 3.6, 1.8, 1.0, 'TurtleBot3\nLiDAR, wheels, IMU', R)
    box(ax, 2.6, 3.9, 1.7, 0.7, 'scan_fix_node\n(+1.8 deg)', L)
    box(ax, 2.6, 2.9, 1.7, 0.7, 'ekf_node\nodom + gyro', L)
    box(ax, 4.9, 3.9, 1.6, 0.7, 'AMCL + map\n(where am I)', L)
    box(ax, 4.9, 2.6, 1.6, 0.9, 'Costmaps\nglobal / local\ninflation 0.20 m', N)
    box(ax, 7.1, 3.9, 1.7, 0.7, 'Global planner\nNavFn (path)', N)
    box(ax, 7.1, 2.6, 1.7, 0.9, 'Local controller\nDWB  or  MPPI', N)
    box(ax, 7.1, 1.2, 1.7, 0.7, 'velocity_smoother', N)
    box(ax, 4.9, 1.2, 1.6, 0.7, 'drive_controller\n(PID, yaw rate)', C)
    box(ax, 9.3, 3.0, 1.5, 1.4, 'experiment_\nrunner\ngoal, timer,\nCSV + rosbag', E)
    arrow(ax, 2.0, 4.25, 2.6, 4.25, '/scan')
    arrow(ax, 2.0, 3.8, 2.6, 3.25, '/odom /imu')
    arrow(ax, 4.3, 4.25, 4.9, 4.25, '/scan_fixed')
    arrow(ax, 4.3, 4.1, 4.9, 3.2)
    arrow(ax, 6.5, 4.25, 7.1, 4.25, 'pose')
    arrow(ax, 7.95, 3.9, 7.95, 3.5, 'path')
    arrow(ax, 6.5, 3.05, 7.1, 3.05)
    arrow(ax, 7.95, 2.6, 7.95, 1.9, '/cmd_vel_nav')
    arrow(ax, 7.1, 1.55, 6.5, 1.55, '/cmd_vel_auto')
    arrow(ax, 4.3, 3.0, 5.4, 1.9, '/ekf/odom')
    arrow(ax, 4.9, 1.55, 1.1, 3.6, '/cmd_vel')
    arrow(ax, 9.3, 3.7, 8.8, 4.25, 'goal')
    ax.text(0.2, 0.4, 'red = robot   green = localization   blue = Nav2 navigation   yellow = control (PID)   grey = experiment',
            fontsize=8.5, color='#333')
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'system.png'), dpi=150)
    plt.close(fig)


def rollout(v_seq, w_seq, dt):
    x = y = th = 0.0
    pts = [(0, 0)]
    for v, w in zip(v_seq, w_seq):
        th += w * dt
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        pts.append((x, y))
    return pts


def hits(pts, ob):
    return any(math.hypot(px - ob[0], py - ob[1]) < ob[2] + 0.105 for px, py in pts)


def dwa_vs_mppi():
    random.seed(3)
    ob = (0.45, 0.08, 0.07)
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.3))
    for ax in axes:
        ax.add_patch(Rectangle((-0.05, -0.385), 1.0, 0.77, fc='none', ec='k', lw=2))   # 77 cm corridor
        ax.add_patch(Circle(ob[:2], ob[2], fc='#8c564b'))
        ax.add_patch(Circle((0, 0), 0.105, fc='#9ecae1', ec='k'))
        ax.plot([0, 0.95], [0, 0], 'b--', lw=1, label='global path')
        ax.set_xlim(-0.15, 1.0)
        ax.set_ylim(-0.45, 0.45)
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
    # DWA: constant (v, w) arcs
    ax = axes[0]
    best, bestc = None, 1e9
    for v in [0.05, 0.1, 0.15]:
        for w in [i * 0.1 for i in range(-10, 11)]:
            pts = rollout([v] * 34, [w] * 34, 0.05)
            hit = hits(pts, ob)
            ax.plot(*zip(*pts), color='#d62728' if hit else '#bbbbbb', lw=0.8, alpha=0.8)
            if not hit:
                c = 32 * abs(pts[-1][1]) - 24 * pts[-1][0]   # stay on path + make progress
                if c < bestc:
                    best, bestc = pts, c
    ax.plot(*zip(*best), color='#d95f02', lw=3, label='chosen arc')
    ax.set_title('DWA (DWB): constant (v, w) arcs, 1.7 s\nkeep the single best   (red = collides, removed)', fontsize=10)
    ax.legend(loc='lower right', fontsize=8)
    # MPPI: noisy sequences, weighted average
    ax = axes[1]
    seqs, costs = [], []
    for _ in range(300):
        w, ws = 0.0, []
        for _k in range(56):
            w = max(-1, min(1, w + random.gauss(0, 0.25)))
            ws.append(w)
        vs = [0.15] * 56
        pts = rollout(vs, ws, 0.05)
        dmin = min(math.hypot(px - ob[0], py - ob[1]) - ob[2] - 0.105 for px, py in pts)
        wall = max(abs(py) for px, py in pts) > 0.385 - 0.105
        cost = 5 * abs(pts[-1][1]) + (1e4 if (dmin < 0 or wall) else 0) + (20 * (0.03 - dmin) if 0 <= dmin < 0.03 else 0)
        seqs.append((vs, ws, pts))
        costs.append(cost)
    cmin = min(costs)
    wts = [math.exp(-(c - cmin) / 0.3) for c in costs]
    s = sum(wts)
    for (vs, ws, pts), wt in zip(seqs, wts):
        ax.plot(*zip(*pts), color='#1b9e77', lw=0.6, alpha=0.15 + 0.85 * wt / max(wts))
    avg = [sum(wt * q[1][k] for q, wt in zip(seqs, wts)) / s for k in range(56)]
    ax.plot(*zip(*rollout([0.15] * 56, avg, 0.05)), color='#00441b', lw=3, label='weighted average')
    ax.set_title('MPPI: random command sequences, 2.8 s\nweighted average by exp(-cost/T)   (dark = low cost)', fontsize=10)
    ax.legend(loc='lower right', fontsize=8)
    fig.suptitle('Same 77 cm corridor and box (top view, robot = blue circle)')
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'dwa_vs_mppi.png'), dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    system()
    dwa_vs_mppi()
