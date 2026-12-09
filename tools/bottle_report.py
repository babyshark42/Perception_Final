#!/usr/bin/env python3
"""bottle_report.py — LiDAR only vs fusion: did the robot get around the bottle?

  python3 tools/bottle_report.py results/bottle_<date> [--bottle-at 1.2] [--bottle-lat 0] [--bottle-r 0.04]

Reads <session>/mppi_<mode>_bottle/summary.csv and run_XX.csv (experiment_runner output).
"along" / "lateral" in run_XX.csv are measured on the start -> goal line, so the bottle is at
(bottle_at, bottle_lat). For every run:
  gap      = closest distance between the robot body (radius 0.105 m) and the bottle surface [m]
             (from the logged robot path; < 0 means the path went through the bottle = hit)
  avoided  = reached the goal AND gap > 0
The operator note (e.g. "hit", "ชน") is shown too: a hit the path does not explain is still a hit.
"""
import argparse
import csv
import math
import os
import statistics as st

ROBOT_R = 0.105   # burger footprint radius [m] (same as robot_radius in nav2_common.yaml)
HIT_WORDS = ('hit', 'ชน', 'collide', 'crash', 'bump')


def load(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def run_gap(run_csv, b_at, b_lat, b_r):
    rows = load(run_csv)
    best = None
    for r in rows:
        a, lat = fnum(r.get('along')), fnum(r.get('lateral'))
        if a is None or lat is None:
            continue
        d = math.hypot(a - b_at, lat - b_lat)
        best = d if best is None else min(best, d)
    return None if best is None else best - ROBOT_R - b_r


def fmt(xs, nd=2):
    xs = [x for x in xs if x is not None]
    if not xs:
        return '-'
    return f'{st.mean(xs):.{nd}f} ± {st.stdev(xs):.{nd}f}' if len(xs) > 1 else f'{xs[0]:.{nd}f}'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('session')
    ap.add_argument('--bottle-at', type=float, default=1.2)
    ap.add_argument('--bottle-lat', type=float, default=0.0)
    ap.add_argument('--bottle-r', type=float, default=0.04)
    a = ap.parse_args()

    table = []
    for mode in ('lidar', 'fusion'):
        d = os.path.join(a.session, f'mppi_{mode}_bottle')
        summ = os.path.join(d, 'summary.csv')
        if not os.path.exists(summ):
            continue
        print(f'\n── {mode.upper()} ({d})')
        print(f'{"run":>3}  {"status":<10} {"time s":>7} {"gap cm":>7} {"min_front m":>11} {"recov":>5}  result   note')
        res = []
        for r in load(summ):
            run = int(r['run'])
            rc = os.path.join(d, f'run_{run:02d}.csv')
            gap = run_gap(rc, a.bottle_at, a.bottle_lat, a.bottle_r) if os.path.exists(rc) else None
            note = r.get('note', '')
            hit_note = any(w in note.lower() for w in HIT_WORDS)
            ok = r['status'] == 'SUCCEEDED'
            hit = hit_note or (gap is not None and gap < 0)
            result = 'HIT' if hit else ('AVOIDED' if ok else 'FAILED')
            res.append(dict(ok=ok, hit=hit, avoided=ok and not hit, t=fnum(r['t_total']),
                            gap=gap, mf=fnum(r['min_front']), rec=fnum(r['recoveries'])))
            g = f'{gap * 100:7.1f}' if gap is not None else '      -'
            print(f'{run:>3}  {r["status"]:<10} {r["t_total"]:>7} {g} {r["min_front"]:>11} '
                  f'{r["recoveries"]:>5}  {result:<8} {note}')
        table.append((mode, res))

    if not table:
        print('no results found under', a.session)
        return
    print('\n── SUMMARY (bottle at %.2f m, lateral %+.2f m, radius %.2f m; robot radius %.3f m)'
          % (a.bottle_at, a.bottle_lat, a.bottle_r, ROBOT_R))
    print(f'{"mode":<7} {"avoided":>8} {"hit":>4} {"failed":>6} {"time s":>14} {"gap cm":>14} {"recoveries":>12}')
    for mode, res in table:
        n = len(res)
        print(f'{mode:<7} {sum(r["avoided"] for r in res):>4}/{n:<3} {sum(r["hit"] for r in res):>4} '
              f'{sum((not r["ok"]) and not r["hit"] for r in res):>6} '
              f'{fmt([r["t"] for r in res], 1):>14} {fmt([r["gap"] * 100 if r["gap"] is not None else None for r in res], 1):>14} '
              f'{fmt([r["rec"] for r in res], 1):>12}')
    print('\ngap = closest robot-body-to-bottle distance from the logged path (needs a correct\n'
          'initial pose: AMCL error shows up here). A clear bottle is invisible to the LiDAR, so\n'
          'min_front cannot show a hit: write "hit" in the note when the robot touches it.')


if __name__ == '__main__':
    main()
