#!/usr/bin/env python3
"""
plot_runs.py - graphs for the obstacle tests.

One run (path file written by nav_mission.py with -p log_traj:=...):
  python3 nav/plot_runs.py run results/nav/runs/A1.csv [--world sim/worlds/iris_arducopter_one_obstacle.world]
  -> A1.png : top-down path, speed vs time, distance to the obstacle vs time, height vs time.
     Orange marks = obstacle first seen in the map, then the first sideways move.

Many runs (results file written with -p log_csv:=...):
  python3 nav/plot_runs.py sweep results/nav/tuning.csv [--by speed] [--split map_range]
  -> tuning.png : time, closest approach, detect distance and mean speed against the chosen column.
"""
import argparse
import csv
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

BLUE, ORANGE, GREY, RED = '#257de0', '#f47230', '#666666', '#ec4647'


def style(ax, xl, yl):
    ax.set_xlabel(xl, color=GREY)
    ax.set_ylabel(yl, color=GREY)
    ax.grid(True, color='#e6e6e6', lw=0.6)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    ax.tick_params(colors=GREY)


def load(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def col(rows, k):
    out = []
    for r in rows:
        try:
            out.append(float(r[k]))
        except (KeyError, ValueError, TypeError):
            out.append(float('nan'))
    return out


def run_plot(path, world, out, models):
    rows = load(path)
    t, x, y, z = col(rows, 't_s'), col(rows, 'x'), col(rows, 'y'), col(rows, 'z')
    sp, dob, lim = col(rows, 'speed'), col(rows, 'dist_obstacle'), col(rows, 'speed_limit')
    cmd = [math.hypot(a, b) for a, b in zip(col(rows, 'cmd_vx'), col(rows, 'cmd_vy'))]
    det, rea = col(rows, 'detected'), col(rows, 'reacted')
    i_det = next((i for i, v in enumerate(det) if v == 1), None)
    i_rea = next((i for i, v in enumerate(rea) if v == 1), None)
    fig, ax = plt.subplots(2, 2, figsize=(12, 8))
    a = ax[0][0]
    if world:
        try:
            sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
            import world_obstacles
            pts, _ = world_obstacles.load_obstacles(world, models, height=1.5)
            a.scatter([p[0] for p in pts], [p[1] for p in pts], s=6, color=GREY, label='obstacle')
        except Exception as e:
            print('could not draw the obstacle:', e)
    a.plot(x, y, color=BLUE, lw=2, label='flown path')
    for i, name in ((i_det, 'obstacle seen'), (i_rea, 'first sideways move')):
        if i is not None:
            a.scatter([x[i]], [y[i]], s=70, color=ORANGE, edgecolor='white', zorder=5)
            a.annotate(f'{name}\n{dob[i]:.1f} m away' if dob[i] == dob[i] else name, (x[i], y[i]),
                       textcoords='offset points', xytext=(6, 12) if name == 'obstacle seen' else (6, -28), fontsize=9, color='#191919')
    a.set_aspect('equal', adjustable='datalim')
    style(a, 'x east (m)', 'y north (m)')
    a.set_title('Path from above', loc='left')
    a.legend(frameon=False, loc='best')
    a = ax[0][1]
    a.plot(t, sp, color=BLUE, lw=2, label='measured speed')
    a.plot(t, cmd, color=GREY, lw=1.2, ls='--', label='command')
    if any(v == v and v < 90 for v in lim) and len(set(round(v, 2) for v in lim)) > 1:
        a.plot(t, lim, color=ORANGE, lw=1.2, label='speed limit (shaping)')
    for i in (i_det, i_rea):
        if i is not None:
            a.axvline(t[i], color=ORANGE, lw=1)
    style(a, 'time (s)', 'speed (m/s)')
    a.set_title('Speed', loc='left')
    a.legend(frameon=False)
    a = ax[1][0]
    a.plot(t, dob, color=BLUE, lw=2)
    a.axhline(0.30, color=RED, lw=1, ls=':')
    a.annotate('0.30 m pass limit', (t[0] if t else 0, 0.30), textcoords='offset points', xytext=(4, 4), fontsize=8, color=GREY)
    for i in (i_det, i_rea):
        if i is not None:
            a.axvline(t[i], color=ORANGE, lw=1)
    style(a, 'time (s)', 'distance to nearest obstacle (m)')
    a.set_title('Distance to the obstacle', loc='left')
    a = ax[1][1]
    a.plot(t, z, color=BLUE, lw=2)
    style(a, 'time (s)', 'height above start (m)')
    a.set_title('Height', loc='left')
    good = [v for v in dob if v == v]
    info = f'time {t[-1]:.1f} s' if t else ''
    if good:
        info += f'   closest approach {min(good):.2f} m'
    sp_ok = [v for v in sp if v == v]
    if sp_ok:
        info += f'   max speed {max(sp_ok):.2f} m/s'
    fig.suptitle(os.path.basename(path) + '   ' + info, x=0.01, ha='left', fontsize=12)
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    print('saved', out)


def sweep_plot(path, by, out, split):
    rows = load(path)
    rows = [r for r in rows if r.get('planner') == 'mppi']
    if not rows:
        sys.exit('no mppi rows in ' + path)
    xs = col(rows, by)
    ok = [r.get('result') == 'PASS' for r in rows]
    keys = [r.get(split, '') if split else '' for r in rows]
    names = sorted(set(keys))
    palette = [BLUE, ORANGE, '#00b894', '#6a4ce2']
    colour = {n: palette[i % len(palette)] for i, n in enumerate(names)}
    panels = [('secs', 'time to the goal (s)'), ('min_clear', 'closest approach (m)'),
              ('detect_dist', 'obstacle seen at (m away)'), ('mean_speed', 'mean speed (m/s)')]
    fig, ax = plt.subplots(2, 2, figsize=(12, 8))
    for a, (k, lab) in zip(ax.flat, panels):
        ys = col(rows, k)
        for n in names:
            groups = {}
            for xv, yv, g, kk in zip(xs, ys, ok, keys):
                if kk != n or xv != xv or yv != yv:
                    continue
                a.scatter([xv], [yv], s=60, color=colour[n] if g else RED, marker='o' if g else 'X',
                          edgecolor='white', zorder=3)
                groups.setdefault(xv, []).append(yv)
            if groups:
                ks = sorted(groups)
                a.plot(ks, [sum(groups[g]) / len(groups[g]) for g in ks], color=colour[n], lw=1.2, zorder=2,
                       label=f'{split} {n}' if split else None)
        if k == 'min_clear':
            a.axhline(0.30, color=RED, lw=1, ls=':')
        if split and k == 'secs':
            a.legend(frameon=False)
        style(a, by, lab)
        a.set_title(lab, loc='left')
    fig.suptitle(f'{os.path.basename(path)}: dots = PASS, red cross = FAIL, line = average per {by}',
                 x=0.01, ha='left', fontsize=12)
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    print('saved', out)


def main():
    p = argparse.ArgumentParser()
    sub = p.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run')
    r.add_argument('file')
    r.add_argument('--world', default='')
    r.add_argument('--models', default='sim/models')
    r.add_argument('--out', default='')
    s = sub.add_parser('sweep')
    s.add_argument('file')
    s.add_argument('--by', default='speed')
    s.add_argument('--split', default='', help='one line per value of this column, e.g. map_range')
    s.add_argument('--out', default='')
    a = p.parse_args()
    out = a.out or os.path.splitext(a.file)[0] + '.png'
    if a.cmd == 'run':
        run_plot(a.file, a.world, out, a.models)
    else:
        sweep_plot(a.file, a.by, out, a.split)


if __name__ == '__main__':
    main()
