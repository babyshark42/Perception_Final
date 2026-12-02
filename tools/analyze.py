#!/usr/bin/env python3
"""analyze.py — figures + summary table from results/<controller>_<case>/run_XX.csv

  python3 -s ~/Perception_Final/tools/analyze.py [results_dir] [out_dir]
  (-s: ignore ~/.local, whose numpy 2 breaks the system matplotlib)

Default: results_dir = ~/Perception_Final/results, out_dir = ~/Perception_Final/report/figures
Writes:
  paths_static.png   robot paths on the map, DWB vs MPPI, static obstacle
  paths_cross.png    robot paths on the map, DWB vs MPPI, person crossing R->L
  times.png          total time and straight-segment time per run
  speed.png          forward speed along the route (distance driven) per run
  summary.csv        mean / SD per condition (also printed)
"""
import csv
import glob
import math
import os
import statistics as st
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.expanduser('~/Perception_Final')
RES = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'results')
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, 'report', 'figures')
MAP = os.path.join(ROOT, 'maps', 'l_field')
# (folder under results/, label). DWB static A = first 10 runs (inflation 0.35, goal tol 0.10),
# DWB static B = 5 runs after the parameter change, MPPI static = all 10 runs (incl. excluded/run_10).
CONDS = [('old_infl035/dwb_static', 'DWB static A'), ('dwb_static', 'DWB static B'),
         ('mppi_static', 'MPPI static'),
         ('dwb_cross_rl', 'DWB crossing R->L'), ('mppi_cross_rl', 'MPPI crossing R->L')]
STATIC, CROSS = CONDS[:3], CONDS[3:]
COLORS = {'dwb': '#d95f02', 'mppi': '#1b9e77'}


def load_runs(cond):
    runs = []
    files = glob.glob(os.path.join(RES, cond, 'run_*.csv')) + \
        glob.glob(os.path.join(RES, cond, 'excluded', 'run_*.csv'))
    for f in sorted(files, key=lambda x: os.path.basename(x)):
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(f))]
        # drop samples before a pose jump at the start (initial pose not yet applied)
        start = 0
        for i, (a, b) in enumerate(zip(rows, rows[1:])):
            if math.hypot(b['x'] - a['x'], b['y'] - a['y']) > 1.0:
                start = i + 1
        runs.append(rows[start:])
    summary = list(csv.DictReader(open(os.path.join(RES, cond, 'summary.csv'))))
    exc = os.path.join(RES, cond, 'excluded', 'summary_excluded.csv')
    if os.path.exists(exc):
        summary += list(csv.DictReader(open(exc)))
    summary.sort(key=lambda r: int(r['run']))
    return runs, summary


def load_map():
    meta = dict(line.split(':', 1) for line in open(MAP + '.yaml') if ':' in line)
    res = float(meta['resolution'])
    ox, oy = [float(v) for v in meta['origin'].strip(' []\n').split(',')[:2]]
    raw = open(MAP + '.pgm', 'rb').read().split(b'\n', 3)
    w, h = map(int, raw[1].split())
    import numpy as np
    img = np.frombuffer(raw[3], np.uint8).reshape(h, w)
    return img, [ox, ox + w * res, oy, oy + h * res]


def path_len(rows):
    return sum(math.hypot(b['x'] - a['x'], b['y'] - a['y']) for a, b in zip(rows, rows[1:]))


def draw_paths(pairs, fname, title):
    img, ext = load_map()
    fig, axes = plt.subplots(1, len(pairs), figsize=(5.5 * len(pairs), 4.6), sharey=True)
    for ax, (cond, label) in zip(axes, pairs):
        ax.imshow(img, cmap='gray', extent=ext, vmin=0, vmax=255)
        ctrl = os.path.basename(cond).split('_')[0]
        runs, _ = load_runs(cond)
        for rows in runs:
            ax.plot([r['x'] for r in rows], [r['y'] for r in rows], color=COLORS[ctrl], lw=1.0, alpha=0.8)
            cue = next((r for r in rows if r['cue'] > 0), None)
            if cue:
                ax.plot(cue['x'], cue['y'], 'k^', ms=4)
        ax.plot(0, 0, 'bo', ms=6)
        ax.plot(2.679, -2.755, 'r*', ms=10)
        ax.set_title(f'{label} ({len(runs)} runs)')
        ax.set_xlim(-0.4, 3.4)
        ax.set_ylim(-3.4, 0.5)
        ax.set_aspect('equal')
        ax.set_xlabel('x [m]')
    axes[0].set_ylabel('y [m]')
    fig.suptitle(title + '   (blue = start, red star = goal, triangle = GO cue)')
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, fname), dpi=150)
    plt.close(fig)


def main():
    os.makedirs(OUT, exist_ok=True)
    draw_paths(STATIC, 'paths_static.png', 'Static obstacle')
    draw_paths(CROSS, 'paths_cross.png', 'Person crossing right -> left')

    # times
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.2))
    for ax, key, lab in ((axes[0], 't_total', 'total time [s]'), (axes[1], 't_straight', 'time in straight segment [s]')):
        for i, (cond, label) in enumerate(CONDS):
            _, summ = load_runs(cond)
            v = [float(r[key]) for r in summ]
            ctrl = os.path.basename(cond).split('_')[0]
            ax.scatter([i] * len(v), v, color=COLORS[ctrl], alpha=0.7)
            ax.hlines(st.mean(v), i - 0.25, i + 0.25, color='k')
        ax.set_xticks(range(len(CONDS)))
        ax.set_xticklabels([c[1].replace(' ', '\n', 1) for c in CONDS])
        ax.set_ylabel(lab)
        ax.grid(axis='y', alpha=0.3)
    fig.suptitle('Each dot = one run, black bar = mean')
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'times.png'), dpi=150)
    plt.close(fig)

    # speed along the route
    fig, axes = plt.subplots(2, 3, figsize=(14, 6), sharex=True, sharey=True)
    axes[1, 2].axis('off')
    for ax, (cond, label) in zip(list(axes[0]) + list(axes[1, :2]), CONDS):
        runs, _ = load_runs(cond)
        ctrl = os.path.basename(cond).split('_')[0]
        for rows in runs:
            d, acc = [], 0.0
            for a, b in zip(rows, rows[1:]):
                acc += math.hypot(b['x'] - a['x'], b['y'] - a['y'])
                d.append(acc)
            v = [r['v_odom'] for r in rows[1:]]
            k = 10                                   # 0.5 s moving average (odom is noisy)
            vs = [sum(v[max(0, i - k):i + 1]) / len(v[max(0, i - k):i + 1]) for i in range(len(v))]
            ax.plot(d, vs, color=COLORS[ctrl], lw=1.0, alpha=0.8)
        ax.axvspan(2.4 + 1.30, 2.4 + 2.05, color='gold', alpha=0.25)   # walk zone (approx.)
        ax.set_title(label)
        ax.grid(alpha=0.3)
    for ax in list(axes[1, :2]) + [axes[0, 2]]:
        ax.set_xlabel('distance driven [m]')
    for ax in axes[:, 0]:
        ax.set_ylabel('forward speed [m/s]')
    fig.suptitle('Forward speed (0.5 s moving average) vs distance driven   (yellow = walk zone, approx.)')
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'speed.png'), dpi=150)
    plt.close(fig)

    # summary table
    rows_out = []
    for cond, label in CONDS:
        runs, summ = load_runs(cond)
        n = len(summ)
        ok = sum(1 for r in summ if r['status'] == 'SUCCEEDED')
        def ms(key, vals=None):
            v = vals if vals is not None else [float(r[key]) for r in summ if r[key] != '']
            return (st.mean(v), st.stdev(v) if len(v) > 1 else 0.0)
        # closest approach to anything in front while moving (obstacle / person / walls)
        fmin = [min(r['min_front'] for r in rows if r['v_odom'] > 0.02) for rows in runs]
        stand = []
        for rows in runs:
            acc, tot, dl = 0.0, path_len(rows), []
            for a, b2 in zip(rows, rows[1:]):
                acc += math.hypot(b2['x'] - a['x'], b2['y'] - a['y'])
                dl.append((acc, b2))
            stand.append(sum(0.05 for d, r in dl if 0.3 < d < tot - 0.3 and abs(r['v_odom']) < 0.03))
        succ_t = [float(r['t_total']) for r in summ if r['status'] == 'SUCCEEDED']
        plen = [path_len(rows) for rows in runs]
        rows_out.append(dict(condition=label, runs=n, success=f'{ok}/{n}',
                             t_total='%.1f ± %.1f' % ms('t_total'),
                             t_straight='%.1f ± %.1f' % ms('t_straight'),
                             path_len='%.2f ± %.2f' % ms(None, plen),
                             min_front='%.2f ± %.2f' % ms(None, fmin),
                             t_total_success='%.1f ± %.1f' % ms(None, succ_t),
                             stand='%.1f ± %.1f' % ms(None, stand),
                             recoveries='%.1f' % st.mean([float(r['recoveries']) for r in summ])))
    with open(os.path.join(OUT, 'summary.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows_out[0]))
        w.writeheader()
        w.writerows(rows_out)
    for r in rows_out:
        print(r)


if __name__ == '__main__':
    main()
