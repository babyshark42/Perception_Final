#!/usr/bin/env python3
"""report_stats.py - statistics + figures for the camera-LiDAR fusion report (8 Dec data).

  source env.sh && python3 tools/report_stats.py

Writes report/figures/fusion_*.png and report/fusion_stats.html (table snippet).
Statistics: per case mean, SD, median, min-max; LiDAR vs fusion compared with the
Mann-Whitney U test (two-sided, exact). Rank-based because n = 5 per group is too small
to assume a normal distribution. With 5 vs 5 the smallest possible p is 0.008.
"""
import csv
import datetime
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib import font_manager  # noqa: E402
from scipy.stats import mannwhitneyu  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tools'))
import analyze_fusion as A  # noqa: E402

OUT = os.path.join(ROOT, 'report', 'figures')
LIDAR, FUSION = '#257de0', '#f47230'          # validated categorical pair (light surface)
INK, INK2, GRID = '#191919', '#666666', '#e6e6e6'

CASES = [  # (label, lidar summary dir, fusion summary dir, lidar bag, fusion bag)
    ('ขวดใส', 'fusion_20261208_1442/mppi_lidar_static_bottle', 'fusion_20261208_1442/mppi_fusion_static_bottle',
     'fusion_20261208_1442/1_lidar_static_bottle', 'fusion_20261208_1442/2_fusion_static_bottle'),
    ('คนเดิน ขวา→ซ้าย', 'fusion_20261208_1442/mppi_lidar_cross_rl', 'fusion_20261208_1442/mppi_fusion_cross_rl',
     'fusion_20261208_1442/3_lidar_cross_rl', 'fusion_20261208_1442/4_fusion_cross_rl'),
    ('คนเดิน ซ้าย→ขวา', 'fusion_20261208_1603/mppi_lidar_cross_lr', 'fusion_20261208_1612/mppi_fusion_cross_lr',
     'fusion_20261208_1603/5_lidar_cross_lr', 'fusion_20261208_1612/6_fusion_cross_lr'),
]
METRICS = [('t_total', 'Run time (s)'), ('min_front', 'Closest front distance min_front (m)'),
           ('recoveries', 'Recoveries per run')]
# English case names for figures (the Thai names stay in the HTML/CSV tables)
PLOT_NAME = {'ขวดใส': 'Clear bottle', 'คนเดิน ขวา→ซ้าย': 'Person crossing R to L',
             'คนเดิน ซ้าย→ขวา': 'Person crossing L to R'}
# Thai metric names for the HTML table (figures keep the English METRICS labels)
TABLE_METRIC = {'t_total': 'เวลาวิ่ง (s)', 'min_front': 'ระยะใกล้สุดด้านหน้า min_front (m)',
                'recoveries': 'จำนวน recovery ต่อรอบ'}
PLOT_TICK = {'ขวดใส': 'Clear\nbottle', 'คนเดิน ขวา→ซ้าย': 'Person\nR to L', 'คนเดิน ซ้าย→ขวา': 'Person\nL to R'}


def setup_font():
    for f in font_manager.findSystemFonts():
        if 'THSarabunNew' in f.replace(' ', ''):
            font_manager.fontManager.addfont(f)
    plt.rcParams.update({'font.family': 'TH Sarabun New', 'font.size': 17, 'axes.edgecolor': INK2,
                         'axes.labelcolor': INK, 'xtick.color': INK2, 'ytick.color': INK2,
                         'axes.spines.top': False, 'axes.spines.right': False, 'figure.dpi': 150})


def load(d):
    return list(csv.DictReader(open(os.path.join(ROOT, 'results', d, 'summary.csv'))))


def vals(rows, k, ok_only=False):
    return np.array([float(r[k]) for r in rows if (r['status'] == 'SUCCEEDED' or not ok_only) and r[k] != ''])


def stats_table():
    out = ['<table width="100%" border="1" cellpadding="3"><tr><th>กรณี</th><th>ตัวชี้วัด</th>'
           '<th>LiDAR mean ± SD</th><th>LiDAR median [min–max]</th><th>Fusion mean ± SD</th>'
           '<th>Fusion median [min–max]</th><th>p (Mann-Whitney U)</th><th>แปลผล (α = 0.05)</th></tr>']
    csv_rows = []
    for name, dl, df, _, _ in CASES:
        L, F = load(dl), load(df)
        for k, lab in METRICS:
            a, b = vals(L, k, k == 't_total'), vals(F, k, k == 't_total')
            # exact p is only valid without ties; recovery counts have many ties (lots of 0)
            # -> normal approximation with tie correction (+ continuity) in that case
            ties = len(np.unique(np.concatenate([a, b]))) < len(a) + len(b)
            p = mannwhitneyu(a, b, alternative='two-sided',
                             method='asymptotic' if ties else 'exact').pvalue
            tie_mark = '†' if ties else ''
            fmt = '%.1f' if k == 't_total' else ('%.3f' if k == 'min_front' else '%.1f')
            s = lambda x: f'{fmt % x.mean()} ± {fmt % x.std(ddof=1)}'  # noqa: E731
            m = lambda x: f'{fmt % np.median(x)} [{fmt % x.min()}–{fmt % x.max()}]'  # noqa: E731
            sig = 'ต่างอย่างมีนัยสำคัญ' if p < 0.05 else 'ไม่พบความต่างที่มีนัยสำคัญ'
            out.append(f'<tr><td>{name}</td><td class="l">{TABLE_METRIC[k]}</td><td>{s(a)} (n={len(a)})</td><td>{m(a)}</td>'
                       f'<td>{s(b)} (n={len(b)})</td><td>{m(b)}</td><td>{p:.3f}{tie_mark}</td><td class="l">{sig}</td></tr>')
            csv_rows.append([name, k, len(a), a.mean(), a.std(ddof=1), np.median(a),
                             len(b), b.mean(), b.std(ddof=1), np.median(b), p])
    out.append('</table>')
    with open(os.path.join(ROOT, 'report', 'fusion_stats.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['case', 'metric', 'n_lidar', 'mean_lidar', 'sd_lidar', 'median_lidar',
                    'n_fusion', 'mean_fusion', 'sd_fusion', 'median_fusion', 'p_mannwhitney'])
        w.writerows(csv_rows)
    open(os.path.join(ROOT, 'report', 'fusion_stats.html'), 'w').write('\n'.join(out))
    for r in csv_rows:
        print('%-16s %-10s L %.3f (%.3f)  F %.3f (%.3f)  p=%.3f' % (r[0], r[1], r[3], r[5], r[7], r[9], r[10]))


def fig_metrics():
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.6))
    rng = np.random.default_rng(1)
    for ax, (k, lab) in zip(axes, METRICS):
        for i, (name, dl, df, _, _) in enumerate(CASES):
            for j, (d, col) in enumerate(((dl, LIDAR), (df, FUSION))):
                rows = load(d)
                v = vals(rows, k)
                bad = np.array([r['status'] != 'SUCCEEDED' for r in rows if r[k] != ''])
                x = i + (-0.18 if j == 0 else 0.18) + rng.uniform(-0.05, 0.05, len(v))
                ax.scatter(x[~bad], v[~bad], s=46, color=col, edgecolor='white', linewidth=1.2, zorder=3)
                if bad.any():   # failed run: hollow marker
                    ax.scatter(x[bad], v[bad], s=46, facecolor='white', edgecolor=col, linewidth=1.6, zorder=3)
                med = np.median(v)
                ax.plot([x.mean() - 0.13, x.mean() + 0.13], [med, med], color=INK, lw=2, zorder=4)
        ax.set_xticks(range(len(CASES)))
        ax.set_xticklabels([PLOT_TICK[c[0]] for c in CASES])
        ax.set_title(lab, color=INK, fontsize=19)
        ax.yaxis.grid(True, color=GRID, lw=1)
        ax.set_axisbelow(True)
    h = [plt.Line2D([], [], marker='o', ls='', color=LIDAR, ms=8, label='LiDAR only'),
         plt.Line2D([], [], marker='o', ls='', color=FUSION, ms=8, label='Camera-LiDAR fusion'),
         plt.Line2D([], [], color=INK, lw=2, label='Median'),
         plt.Line2D([], [], marker='o', ls='', mfc='white', mec=INK2, ms=8, label='Failed run')]
    fig.legend(handles=h, loc='upper center', ncol=4, frameon=False, bbox_to_anchor=(0.5, 1.02))
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(os.path.join(OUT, 'fusion_metrics.png'))
    plt.close(fig)


def run_windows(sumdir):
    """(t_start, t_end) of each run from summary.csv: stamp = run end (checked against the bag)."""
    w = []
    for r in load(sumdir):
        end = datetime.datetime.strptime(r['stamp'], '%Y-%m-%d %H:%M:%S').timestamp()
        w.append((end - float(r['t_total']), end))
    return w


def fig_progress():
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.4), sharey=True)
    for ax, (name, dl, df, bl, bf) in zip(axes, CASES[:2]):
        for d, b, col, lab in ((dl, bl, LIDAR, 'LiDAR only'), (df, bf, FUSION, 'Camera-LiDAR fusion')):
            m2o, o2b, _, _ = A.read(os.path.join(ROOT, 'bags', b))
            for n, (t0, t1) in enumerate(run_windows(d)):
                ts = np.arange(t0, min(t1, t0 + 60), 0.25)
                P = np.array([A.pose_at(m2o, o2b, t)[:2] for t in ts])
                dist = np.hypot(P[:, 0] - P[0, 0], P[:, 1] - P[0, 1])
                ax.plot(ts - t0, dist, color=col, lw=2, alpha=0.85, label=lab if n == 0 else None)
        ax.set_title(PLOT_NAME[name], color=INK, fontsize=19)
        ax.set_xlabel('Time since goal sent (s)')
        ax.grid(True, color=GRID, lw=1)
        ax.set_axisbelow(True)
        ax.set_xlim(0, 60)
    axes[0].set_ylabel('Distance from start (m)')
    axes[0].legend(frameon=False, loc='lower right')
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'fusion_progress.png'))
    plt.close(fig)


def fig_paths():
    fig, axes = plt.subplots(1, 2, figsize=(11, 5.2), sharey=True)
    name, dl, df, bl, bf = CASES[0]
    for ax, (d, b, col, lab) in zip(axes, ((dl, bl, LIDAR, 'LiDAR only'), (df, bf, FUSION, 'Camera-LiDAR fusion'))):
        m2o, o2b, _, _ = A.read(os.path.join(ROOT, 'bags', b))
        for t0, t1 in run_windows(d):
            ts = np.arange(t0, t1, 0.2)
            P = np.array([A.pose_at(m2o, o2b, t)[:2] for t in ts])
            ax.plot(P[:, 0], P[:, 1], color=col, lw=1.8, alpha=0.8)
        ax.add_patch(plt.Circle((1.20, -0.12), 0.04, color=INK))
        ax.annotate('Clear bottle (approx.)', (1.20, -0.12), (1.25, -0.75), color=INK, fontsize=15,
                    arrowprops=dict(arrowstyle='-', color=INK2))
        ax.plot(0, 0, marker='s', color=INK2, ms=7)
        ax.annotate('Start', (0, 0), (-0.05, 0.22), color=INK2, fontsize=15)
        ax.set_title(f'{lab} (5 runs)', color=INK, fontsize=19)
        ax.set_xlabel('map x (m)')
        ax.set_aspect('equal')
        ax.grid(True, color=GRID, lw=1)
        ax.set_axisbelow(True)
    axes[0].set_ylabel('map y (m)')
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'fusion_paths.png'))
    plt.close(fig)


def fig_yolo():
    labels = ['CPU\n(PC idle)', 'CPU\n(Nav2 running)', 'GPU GTX 960M\n(PC idle)', 'GPU GTX 960M\n(Nav2 running)']
    v = [16.1, 2.4, 30.8, 23.5]
    fig, ax = plt.subplots(figsize=(8, 4))
    bars = ax.bar(range(4), v, width=0.55, color=LIDAR)
    for b, x in zip(bars, v):
        ax.text(b.get_x() + b.get_width() / 2, x + 0.6, f'{x:g} Hz', ha='center', color=INK, fontsize=17)
    ax.axhline(30, color=INK2, lw=1, ls='--')
    ax.text(3.45, 30.6, 'Camera 30 fps', color=INK2, ha='right', fontsize=15)
    ax.set_xticks(range(4))
    ax.set_xticklabels(labels)
    ax.set_ylabel('YOLO frames processed per second')
    ax.yaxis.grid(True, color=GRID, lw=1)
    ax.set_axisbelow(True)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'fusion_yolo_rate.png'))
    plt.close(fig)


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    setup_font()
    stats_table()
    fig_metrics()
    fig_yolo()
    fig_progress()
    fig_paths()
    print('figures ->', OUT)
