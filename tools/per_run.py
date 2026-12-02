#!/usr/bin/env python3
"""per_run.py — one row per run and one path plot per run, for every condition used in the report.
  python3 -s tools/per_run.py  -> report/figures/per_run.csv, report/figures/runs_<cond>.png
"""
import csv
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, os.path.dirname(__file__))
import analyze as A  # noqa: E402


def stand_time(rows):
    acc, tot, t = 0.0, A.path_len(rows), 0.0
    for a, b in zip(rows, rows[1:]):
        acc += math.hypot(b['x'] - a['x'], b['y'] - a['y'])
        if 0.3 < acc < tot - 0.3 and abs(b['v_odom']) < 0.03:
            t += 0.05
    return t


def main():
    img, ext = A.load_map()
    table = []
    for cond, label in A.CONDS:
        runs, summ = A.load_runs(cond)
        ctrl = os.path.basename(cond).split('_')[0]
        n = len(runs)
        cols = 5
        rws = math.ceil(n / cols)
        fig, axes = plt.subplots(rws, cols, figsize=(3.0 * cols, 3.1 * rws), squeeze=False)
        for k, ax in enumerate(axes.flat):
            if k >= n:
                ax.axis('off')
                continue
            rows, s = runs[k], summ[k]
            ax.imshow(img, cmap='gray', extent=ext, vmin=0, vmax=255)
            ax.plot([r['x'] for r in rows], [r['y'] for r in rows], color=A.COLORS[ctrl], lw=1.4)
            cue = next((r for r in rows if r['cue'] > 0), None)
            if cue and 'cross' in cond:
                ax.plot(cue['x'], cue['y'], 'k^', ms=5)
            ax.plot(0, 0, 'bo', ms=4)
            ax.plot(2.679, -2.755, 'r*', ms=8)
            ax.set_xlim(-0.4, 3.4)
            ax.set_ylim(-3.4, 0.5)
            ax.set_aspect('equal')
            ax.set_xticks([])
            ax.set_yticks([])
            st_ = stand_time(rows)
            ax.set_title(f"run {s['run']}  {s['status'][:4]}  {float(s['t_total']):.1f} s", fontsize=9)
            table.append(dict(condition=label, run=s['run'], status=s['status'], t_total=s['t_total'],
                              t_straight=s['t_straight'], path_len='%.2f' % A.path_len(rows),
                              min_front='%.3f' % min(r['min_front'] for r in rows if r['v_odom'] > 0.02),
                              stand_s='%.1f' % st_, recoveries=s['recoveries'], note=s['note']))
        fig.suptitle(f'{label}: path of every run (title = run, status, total time)')
        fig.tight_layout()
        fig.savefig(os.path.join(A.OUT, f"runs_{os.path.basename(cond)}.png"), dpi=130)
        plt.close(fig)
    with open(os.path.join(A.OUT, 'per_run.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(table[0]))
        w.writeheader()
        w.writerows(table)
    for r in table:
        print(' | '.join(str(v) for v in r.values()))


if __name__ == '__main__':
    main()
