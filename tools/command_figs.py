#!/usr/bin/env python3
"""command_figs.py — how the commands of DWB and MPPI look (report section 7.4).
  python3 -s tools/command_figs.py  -> report/figures/commands.png
Left: histogram of commanded forward speed (all runs, /cmd_vel as logged by the runner).
Right: commanded yaw rate along one run of each controller (static obstacle).
"""
import csv
import glob
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

RES = os.path.expanduser('~/Perception_Final/results')
OUT = os.path.expanduser('~/Perception_Final/report/figures')
SETS = {'DWB': ['old_infl035/dwb_static', 'dwb_static', 'dwb_cross_rl'],
        'MPPI': ['mppi_static', 'mppi_cross_rl']}
COL = {'DWB': '#d95f02', 'MPPI': '#1b9e77'}


def rows_of(f):
    return [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(f))]


def main():
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(13, 4.2))
    for ctrl, dirs in SETS.items():
        v = []
        for d in dirs:
            for f in glob.glob(os.path.join(RES, d, 'run_*.csv')):
                v += [r['v_cmd'] for r in rows_of(f) if r['v_cmd'] > 0.001]
        a1.hist(v, bins=[i * 0.001 for i in range(0, 161)], color=COL[ctrl], alpha=0.6,
                label=f'{ctrl} ({len(set(round(x, 4) for x in v))} distinct values)', density=True)
    for k in range(1, 20):
        a1.axvline(k * 0.15 / 19, color='grey', lw=0.4, ls=':')
    a1.set_yscale('log')
    a1.set_xlabel('commanded forward speed v [m/s]   (dotted = DWB sample grid 0.15/19)')
    a1.set_ylabel('density (log)')
    a1.set_title('Commanded speed distribution, all runs')
    a1.legend(fontsize=9)
    for ctrl, f, lab in (('DWB', 'old_infl035/dwb_static/run_01.csv', 'DWB static A, run 1'),
                         ('MPPI', 'mppi_static/run_01.csv', 'MPPI static, run 1')):
        rows = rows_of(os.path.join(RES, f))
        a2.plot([r['t'] for r in rows], [r['w_cmd'] for r in rows], color=COL[ctrl], lw=1, label=lab)
    a2.axhline(0, color='k', lw=0.5)
    a2.set_xlabel('time [s]')
    a2.set_ylabel('commanded yaw rate w [rad/s]')
    a2.set_title('Yaw-rate command during one run (static obstacle in leg 1)')
    a2.legend(fontsize=9)
    a2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'commands.png'), dpi=150)


if __name__ == '__main__':
    main()
