#!/usr/bin/python3
"""Two figures per planner and goal on the SLAM map, paper and alternative weights together:
<name>_map.png                    trajectories on the map + a box explaining each line
<name>_velocity_acceleration.png  |v| and |a| against time + a box with each run's numbers
Only runs that reached the goal are drawn; if none did, the failed run that ended closest to it.

Reads only the saved trial files (nav2/results/<setting>_run<k>/<goal>.npz and the same under
results/diagonal/). Numbers are computed as in report.py: v is the speed commanded by DWA,
|a| = |change of commanded speed| / 0.1 s, so a sudden stop shows as a spike.

    python dwa_figures.py
Output: slam_results/6_dwa_figures/<planner>_goal_<A|B|C>_{map,velocity_acceleration}.png
"""
import json
import os

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml
from matplotlib.lines import Line2D
from PIL import Image

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.join(ROOT, 'slam_results', '6_dwa_figures')
DT = 0.1
V_LIM, A_LIM = 2.0, 0.5                     # DWA limits in params_paper.yaml / params_optimized.yaml
GOALS = json.load(open(os.path.join(HERE, 'goals.json')))['test']
PLANNERS = (('NavFn A*', 'navfn', os.path.join(HERE, 'results')),
            ('Diagonal A*', 'diagonal', os.path.join(HERE, 'results', 'diagonal')))
SETTINGS = (('paper', 'paper Table 3'), ('optimized', 'alternative weights'))
PLAN_COLOR, MUTED = '#2a78d6', '#52514e'

meta = yaml.safe_load(open(os.path.join(ROOT, 'maps', 'turtlebot3_house.yaml')))
IMAGE = np.array(Image.open(os.path.join(ROOT, 'maps', meta['image'])))
OX, OY, RES = meta['origin'][0], meta['origin'][1], meta['resolution']
EXTENT = [OX, OX + IMAGE.shape[1] * RES, OY, OY + IMAGE.shape[0] * RES]


def load(path):
    """Same processing as report.py: drop the final stop Nav2 adds, a = dv/dt of the command."""
    z = dict(np.load(path, allow_pickle=True))
    r = dict(result=str(z['result']), time=float(z['time_s']), plan=z['plan'], pose=z['pose'],
             goal=z['goal'], t=np.zeros(0), v=np.zeros(0), a=np.zeros(0))
    if z['cmd'].size:
        c, n = z['cmd'], len(z['cmd'])
        while n > 1 and c[n - 1, 2] == 0 and c[n - 1, 3] == 0:
            n -= 1
        r.update(t=np.arange(1, n + 1) * DT, v=c[:n, 2], a=np.diff(np.r_[0, c[:n, 2]]) / DT)
    if r['pose'].size:
        p = r['pose'][:, 1:]
        r['travelled'] = float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())
        r['end_to_goal'] = float(np.linalg.norm(p[-1] - r['goal']))
    else:
        r['travelled'], r['end_to_goal'] = 0.0, float(np.linalg.norm(r['goal']))
    return r


def load_runs(folder, setting, goal):
    runs = []
    for k in (1, 2, 3):
        f = os.path.join(folder, f'{setting}_run{k}', goal + '.npz')
        if os.path.exists(f):
            runs.append((k, load(f)))
    return runs


def peaks(r):
    return (float(np.abs(r['v']).max()) if r['v'].size else 0.0,
            float(np.abs(r['a']).max()) if r['a'].size else 0.0)


def add_box(ax, handles, labels, note):
    ax.axis('off')
    legend = ax.legend(handles, labels, loc='upper left', fontsize=8.5, labelspacing=1.1,
                       borderpad=0.9, handlelength=2.2, frameon=True, title='What each line shows',
                       title_fontsize=10, alignment='left')
    legend.get_frame().set_edgecolor('#b0b0b0')
    ax.text(0.02, 0.02, note, transform=ax.transAxes, fontsize=8, color=MUTED, va='bottom')


def select(runs):
    """Runs that reached the goal; if none did, only the failed run that ended closest to it."""
    ok = [(k, r) for k, r in runs if r['result'] == 'reached']
    if ok:
        return ok, f"{len(ok)}/{len(runs)} reached"
    k, r = min(runs, key=lambda kr: kr[1]['end_to_goal'])
    return [(k, r)], f"0/{len(runs)} reached, best failed run {k} shown"


# paper: orange, alternative weights: green; a second run of the same setting is dashed
SETTING_COLORS = {'paper': '#eb6834', 'optimized': '#1baf7a'}
RUN_STYLES = ('-', '--', '-.')


def lines(sets):
    """(setting, setting_label, k, r, color, linestyle) for every run drawn."""
    out = []
    for setting, label, runs, _ in sets:
        for i, (k, r) in enumerate(runs):
            out.append((setting, label, k, r, SETTING_COLORS[setting], RUN_STYLES[i]))
    return out


def title(planner, goal, sets, what):
    notes = ' | '.join(f"{label}: {note}" for _, label, _, note in sets)
    return (f"{planner} + Nav2 DWA, goal {goal[0]} ({goal.split('_', 1)[1].replace('_', ' ')}), "
            f"paper vs alternative weights: {what}\n{notes}")


def map_figure(planner, goal, sets, path):
    fig = plt.figure(figsize=(12, 6.8))
    gs = fig.add_gridspec(1, 2, width_ratios=[1, 0.68])
    ax_map, ax_box = fig.add_subplot(gs[0]), fig.add_subplot(gs[1])
    ax_map.imshow(IMAGE, cmap='gray', vmin=0, vmax=255, extent=EXTENT, interpolation='nearest')
    drawn = lines(sets)
    goal_xy = drawn[0][3]['goal']

    # global plans: one line if both settings planned the same path, else one per setting
    plans = []
    for setting, label, runs, _ in sets:
        plan = next((r['plan'] for _, r in runs if r['plan'].size), None)
        if plan is not None:
            plans.append((setting, label, plan))
    same = (len(plans) == 2 and plans[0][2].shape == plans[1][2].shape
            and np.abs(plans[0][2] - plans[1][2]).max() < 0.05)
    handles, labels = [], []
    for setting, label, plan in (plans[:1] if same else plans):
        color = PLAN_COLOR if same else SETTING_COLORS[setting]
        ax_map.plot(*plan.T, ':', c=color, lw=1.6)
        handles.append(Line2D([], [], ls=':', c=color, lw=1.6))
        length = np.linalg.norm(np.diff(plan, axis=0), axis=1).sum()
        labels.append(f"Global plan ({planner}{'' if same else ', ' + label}), {length:.1f} m")

    pts = [np.zeros((1, 2)), goal_xy[None]] + [p for *_, p in plans]
    any_failed = False
    for setting, label, k, r, color, ls in drawn:
        ok = r['result'] == 'reached'
        if r['pose'].size:
            p = r['pose'][:, 1:]
            pts.append(p)
            ax_map.plot(*p.T, c=color, ls=ls, lw=1.9)
            if not ok:
                any_failed = True
                ax_map.plot(*p[-1], 'x', c=color, ms=11, mew=2.5, zorder=6)
        handles.append(Line2D([], [], c=color, ls=ls, lw=2))
        labels.append(f"{label}, run {k}: {'REACHED' if ok else 'FAILED (' + r['result'] + ')'}\n"
                      f"time {r['time']:.1f} s, travelled {r['travelled']:.1f} m"
                      + ('' if ok else f",\nstopped {r['end_to_goal']:.1f} m from the goal"))
    ax_map.plot(0, 0, '*', c=PLAN_COLOR, ms=16, mec='k', zorder=7)
    ax_map.plot(*goal_xy, '*', c='k', ms=16, zorder=7)
    pts = np.vstack(pts)
    lo, hi = pts.min(axis=0) - 0.8, pts.max(axis=0) + 0.8
    ax_map.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), aspect='equal', xlabel='map x (m)',
               ylabel='map y (m)')

    if any_failed:
        handles.append(Line2D([], [], ls='', marker='x', c=MUTED, ms=9, mew=2))
        labels.append('Where a failed run stopped')
    handles += [Line2D([], [], ls='', marker='*', c=PLAN_COLOR, mec='k', ms=13),
                Line2D([], [], ls='', marker='*', c='k', ms=13)]
    labels += ['Start (0, 0)', f'Goal {goal[0]}']
    add_box(ax_box, handles, labels, "Orange: paper Table 3 weights. Green: alternative weights.\n"
                                     "Only runs that reached the goal; if none, the failed run\n"
                                     "that stopped closest to it. Trajectory: AMCL pose.\n"
                                     "Map: black occupied, grey unknown, white free.")
    fig.suptitle(title(planner, goal, sets, 'trajectories'), fontsize=11.5)
    fig.tight_layout()
    fig.savefig(path, dpi=140, bbox_inches='tight')
    plt.close(fig)


def motion_figure(planner, goal, sets, path):
    fig = plt.figure(figsize=(14.5, 6.8))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.3, 0.62])
    ax_v, ax_a, ax_box = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[:, 1])
    drawn = lines(sets)
    handles, labels = [], []
    for setting, label, k, r, color, ls in drawn:
        if r['t'].size:
            ax_v.plot(r['t'], np.abs(r['v']), c=color, ls=ls, lw=1.3)
            ax_a.plot(r['t'], np.abs(r['a']), c=color, ls=ls, lw=1.0)
        pv, pa = peaks(r)
        handles.append(Line2D([], [], c=color, ls=ls, lw=2))
        labels.append(f"{label}, run {k}: {'reached' if r['result'] == 'reached' else 'failed'}, "
                      f"{r['time']:.1f} s\npeak |v| {pv:.2f} m/s\npeak |a| {pa:.2f} m/s²"
                      + (f" ({pa / A_LIM:.0f}x limit)" if pa > A_LIM * 1.05 else ''))
    for ax, lim, label in ((ax_v, V_LIM, '|v| commanded (m/s)'), (ax_a, A_LIM, '|a| = |dv/dt| (m/s²)')):
        ax.axhline(lim, c=MUTED, ls='--', lw=0.9)
        ax.set_ylabel(label)
        ax.grid(alpha=0.3)
    top = max([peaks(d[3])[0] for d in drawn] + [0.1]) * 1.2
    if top < V_LIM:                         # keep the curves readable; say where the limit is
        ax_v.set_ylim(0, top)
        ax_v.text(0.99, 0.96, f'DWA limit {V_LIM} m/s is above this scale', transform=ax_v.transAxes,
                  ha='right', va='top', fontsize=8, color=MUTED)
    ax_a.set_xlabel('simulated time (s)')
    handles.append(Line2D([], [], ls='--', c=MUTED, lw=0.9))
    labels.append(f'DWA limits (both settings): v ≤ {V_LIM} m/s, a ≤ {A_LIM} m/s²')
    add_box(ax_box, handles, labels, "Orange: paper Table 3 weights. Green: alternative weights.\n"
                                     "v: speed DWA commanded each 0.1 s step.\n"
                                     "|a|: change of that speed per step;\n"
                                     "spikes are sudden stops or jumps.")
    fig.suptitle(title(planner, goal, sets, 'speed and acceleration'), fontsize=11.5)
    fig.tight_layout()
    fig.savefig(path, dpi=140, bbox_inches='tight')
    plt.close(fig)


def figure(planner, tag, folder, goal):
    sets = []
    for setting, label in SETTINGS:
        runs = load_runs(folder, setting, goal)
        if runs:
            shown, note = select(runs)
            sets.append((setting, label, shown, note))
    if not sets:
        return None
    base = f"{tag}_goal_{goal[0]}"
    map_figure(planner, goal, sets, os.path.join(OUT, base + '_map.png'))
    motion_figure(planner, goal, sets, os.path.join(OUT, base + '_velocity_acceleration.png'))
    return base


def main():
    os.makedirs(OUT, exist_ok=True)
    for planner, tag, folder in PLANNERS:
        for goal in GOALS:
            name = figure(planner, tag, folder, goal)
            print('saved' if name else 'no data', name or f'{tag} {goal}')


if __name__ == '__main__':
    main()
