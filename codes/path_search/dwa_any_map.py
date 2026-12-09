import argparse
import csv
import json
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pathfinding.core.diagonal_movement import DiagonalMovement

import dwa_matlab_port as dwa
import dwa_random_maps as common
from replicate_5_1 import OUT_DIR, RRT_DEFAULTS, algorithms, path_length, rrt_waypoints, run

ORIGINAL = [0.1, 0.2, 0.1, 3.0]
TUNED_FILE = os.path.join(OUT_DIR, "dwa_pure_tuned", "eval_param.json")
TUNED_SAVED = [0.1, 0.05, 0.01, 2.0]   # what dwa_tune_pure.py chose; used if TUNED_FILE is missing
DEFAULT_WEIGHTS = "original"          # dwa_any_map_tuned.py sets these two
OUT_NAME = "dwa_any_map"
# DWA limits: edit these numbers to change them for every run (or override one run with
# --v-max/--w-max/--a-max/--dw-max). Defaults: the paper's Table 3.
V_MAX = 2.0     # m/s,     largest linear speed
W_MAX = 0.35    # rad/s,   largest angular speed
A_MAX = 0.5     # m/s^2,   largest linear acceleration
DW_MAX = 0.87   # rad/s^2, largest angular acceleration
V_RES, W_RES = 0.02, 0.017   # sampling steps of v (m/s) and w (rad/s) in the dynamic window (Table 3)
DEFAULT_KINEMATIC = (V_MAX, W_MAX, A_MAX, DW_MAX)


def kinematic():
    """The limits in dwa_matlab_port's order: [v max, w max, a max, dw max, v step, w step]."""
    return [V_MAX, W_MAX, A_MAX, DW_MAX, V_RES, W_RES]
# short name -> (display name, fixed colour: categorical slots 1-5, never reassigned).
# The four grid searches are replicate_5_1's; "rrt" is RRT* in continuous space.
SEARCHES = {"dijkstra": ("Dijkstra (Reference)", "#257de0"),
            "euclidean": ("Euclidean Distance", "#f47230"),
            "manhattan": ("Manhattan Distance", "#00b894"),
            "diagonal": ("Diagonal Distance", "#f2a600"),
            "rrt": ("RRT*", "#ee7fac")}


def load_map(path, key=None):
    """Occupancy grid occ[y, x] (1 = obstacle, row 0 = lowest y), start and goal cells (or None)."""
    if path.endswith(".json"):
        with open(path) as f:
            data = json.load(f)
        if "cells" not in data:
            if key is None:
                raise SystemExit(f"{path} holds several maps {list(data)}: choose one with --key")
            data = data[key]
        if isinstance(data, list):
            data = {"cells": data}
        cells = np.array(data["cells"], int).reshape(-1, 2)
        width, height = data.get("size") or (max(10, cells[:, 0].max() + 1), max(10, cells[:, 1].max() + 1))
        occ = np.zeros((height, width), int)
        occ[cells[:, 1], cells[:, 0]] = 1
        start, goal = data.get("start"), data.get("goal")
    else:
        occ = np.flipud(np.loadtxt(path, dtype=int, ndmin=2))   # file: top row = highest y
        start = goal = None
    return occ, start, goal


def eval_params(name):
    if name == "original":
        return ORIGINAL
    if not os.path.exists(TUNED_FILE):
        print(f"{TUNED_FILE} not found: using the saved tuned weights {TUNED_SAVED}")
        return TUNED_SAVED
    with open(TUNED_FILE) as f:
        return json.load(f)


def plan(short, occ, start, goal, finders, a):
    """Waypoints (metres), nodes, planning time (s) and path length (m) of one method."""
    if short == "rrt":                      # replicate_5_1's RRT*, the same as in its figures
        wp, tree, plan_time = rrt_waypoints(occ, start, goal, a.rrt_seed, a.rrt_iters, a.rrt_margin, a.max_seg)
        if wp is None:
            return None, tree, plan_time, None
        return wp, tree, plan_time, float(np.linalg.norm(np.diff(wp, axis=0), axis=1).sum())

    label = SEARCHES[short][0]
    path, nodes, _ = run(finders[label](), occ, start, goal)
    if len(path) < 2:
        raise SystemExit(f"{label}: no path from {start} to {goal} (diagonal rule: {a.diagonal})")
    search_time = float(np.median([run(finders[label](), occ, start, goal)[2] for _ in range(a.repeats)]))
    return np.array(path, float) + 0.5, nodes, search_time, path_length(path, 1.0)


def clean(m):
    """Goal reached without entering an obstacle cell or leaving the map."""
    return m["goal_reached"] and not m["entered_obstacle_cell"] and not m["left_map"]


def plot(r, title, fname):
    """One search: map with its path and the DWA run, and v, dv/dt, w, dw/dt against time."""
    fig = plt.figure(figsize=(15, 7))
    g = fig.add_gridspec(4, 2, width_ratios=[1.1, 1])
    ax = fig.add_subplot(g[:, 0])
    common.draw_map(ax, r)
    ax.set_title(title, color=common.INK)
    ax.set(xlabel="x (m)", ylabel="y (m)")
    ax.legend(loc="upper center", bbox_to_anchor=(.5, -.08), ncol=3, fontsize=8, frameon=False)

    t, v, w = r["log"][:, 0], r["log"][:, 4], r["log"][:, 5]
    rate = lambda q: np.diff(np.r_[0.0, q]) / dwa.DT
    rows = [(v, f"v (m/s), max {V_MAX:g}", [V_MAX]),
            (rate(v), f"dv/dt (m/s²), ±{A_MAX:g}", [-A_MAX, A_MAX]),
            (w, f"ω (rad/s), ±{W_MAX:g}", [-W_MAX, W_MAX]),
            (rate(w), f"dω/dt (rad/s²), ±{DW_MAX:g}", [-DW_MAX, DW_MAX])]
    first = None
    for k, (q, label, limits) in enumerate(rows):
        a = fig.add_subplot(g[k, 1], sharex=first)
        first = first or a
        a.plot(t, q, c=common.BLUE, lw=.9)
        for y in limits:
            a.axhline(y, c=common.MUTED, lw=.8, ls="--")
        a.set_ylabel(label, fontsize=8)
        a.grid(color=common.GRID, lw=.5)
        a.spines[["top", "right"]].set_visible(False)
        a.tick_params(labelsize=8, labelbottom=k == len(rows) - 1)
    a.set_xlabel("time (s)")
    fig.tight_layout()
    fig.savefig(fname, dpi=150)
    plt.close(fig)


def plot_overview(runs, title, fname):
    """All searches side by side: each path and the DWA run on it."""
    cols = min(2, len(runs))
    rows = -(-len(runs) // cols)
    height, width = runs[0]["occ"].shape
    pw, ph = 5.5 * width / max(width, height), 5.5 * height / max(width, height)
    fig, axes = plt.subplots(rows, cols, figsize=(pw * cols + 1, ph * rows + 1.6), squeeze=False)
    for ax in axes.flat[len(runs):]:
        ax.axis("off")
    handles = {}
    for ax, r in zip(axes.flat, runs):
        common.draw_map(ax, {**r, "wp_label": "Waypoints"})      # one legend entry for all panels
        ax.set_title(f"{r['label']}: {r['length']:.2f} m, {r['nodes']} nodes\nDWA: {common.verdict(r['m'])}",
                     fontsize=10, color=common.INK)
        ax.tick_params(labelsize=8, colors=common.MUTED)
        for h, label in zip(*ax.get_legend_handles_labels()):
            handles[label] = h
    fig.suptitle(title, fontsize=12)
    fig.legend(handles.values(), handles.keys(), loc="lower center", ncol=5, frameon=False, fontsize=9)
    fig.tight_layout(rect=(0, .05, 1, .95), h_pad=2.5)
    fig.savefig(fname, dpi=150)
    plt.close(fig)


def plot_comparison(runs, title, fname):
    """One small bar chart per measure, one bar per search. Top row: the search; middle row: DWA;
    bottom row: DWA's peaks against its limits (red dashed: V_MAX, A_MAX, W_MAX of this file).

    DWA time and distance are only drawn for clean runs (a failed run circles until the time
    limit, which would hide the others); a failed run is named instead of drawn."""
    panels = [
        ("Planning: path length (m)", lambda r: r["length"], "{:.2f}", True, None),
        ("Planning: nodes (A*: expanded, RRT*: tree)", lambda r: r["nodes"], "{:d}", True, None),
        ("Planning: time (ms)", lambda r: 1e3 * r["search_time"], "{:.3f}", True, None),
        ("DWA: time to goal (s)", lambda r: r["m"]["time_s"], "{:.1f}", False, None),
        ("DWA: distance driven (m)", lambda r: r["m"]["dwa_length_m"], "{:.2f}", False, None),
        ("DWA: closest obstacle centre (m)", lambda r: r["m"]["min_centre_distance_m"], "{:.2f}", True, None),
        ("DWA: peak speed v (m/s)", lambda r: r["m"]["v_max"], "{:.2f}", True, V_MAX),
        ("DWA: peak |dv/dt| (m/s²)", lambda r: r["m"]["accel_abs_max"], "{:.2f}", True, A_MAX),
        ("DWA: peak |ω| (rad/s)", lambda r: r["m"]["w_abs_max"], "{:.2f}", True, W_MAX),
    ]
    fig, axes = plt.subplots(3, 3, figsize=(15, 3 + 0.55 * len(runs) * 3), sharey=True)
    y = np.arange(len(runs))[::-1]
    for ax, (heading, value, fmt, always, limit) in zip(axes.flat, panels):
        drawn = [(yi, r) for yi, r in zip(y, runs) if always or clean(r["m"])]
        top = max([value(r) for _, r in drawn], default=1) or 1
        for yi, r in zip(y, runs):
            if not (always or clean(r["m"])):
                ax.text(0, yi, f"  {common.verdict(r['m'])}", va="center", fontsize=8, color=common.MUTED)
                continue
            ax.barh(yi, value(r), height=0.62, color=r["color"], edgecolor="white", linewidth=2)
            ax.text(value(r) + 0.02 * top, yi, fmt.format(value(r)), va="center", fontsize=9,
                    color=common.INK)
        if limit is not None:
            top = max(top, limit)
            ax.axvline(limit, c="#d03b3b", ls="--", lw=1.4)
            ax.text(limit, 1.0, f" limit {limit:g}", transform=ax.get_xaxis_transform(), color="#d03b3b",
                    fontsize=8, va="bottom", ha="left")
        ax.set_xlim(0, 1.25 * top)
        ax.set_title(heading + ("   (red dashed: DWA limit)" if limit is not None else ""), fontsize=10,
                     color=common.INK, loc="left", pad=12 if limit is not None else 6)
        ax.grid(axis="x", color=common.GRID, lw=.5)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(labelsize=8, colors=common.MUTED)
    for ax in axes[:, 0]:
        ax.set_yticks(y, [f"{r['label']}  {'✓' if clean(r['m']) else '✗'}" for r in runs], fontsize=9,
                      color=common.INK)
    fig.suptitle(title, fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(fname, dpi=150)
    plt.close(fig)


def print_table(runs):
    head = f"{'search':<22}{'length m':>9}{'nodes':>7}{'search ms':>10}   {'DWA result':<34}{'time s':>7}{'driven m':>9}{'closest m':>10}"
    print(head + "\n" + "-" * len(head))
    for r in runs:
        m = r["m"]
        ok = clean(m)
        t = f"{m['time_s']:.1f}" if ok else "-"
        driven = f"{m['dwa_length_m']:.2f}" if ok else "-"
        print(f"{r['label']:<22}{r['length']:>9.2f}{r['nodes']:>7d}{1e3 * r['search_time']:>10.3f}   "
              f"{common.verdict(m):<34}{t:>7}{driven:>9}{m['min_centre_distance_m']:>10.2f}")
    best = [r for r in runs if clean(r["m"])]
    if best:
        fastest = min(best, key=lambda r: r["m"]["time_s"])
        print(f"\nfastest clean DWA run: {fastest['label']} ({fastest['m']['time_s']:.1f} s)")
    print(f"shortest path: {min(r['length'] for r in runs):.2f} m; "
          f"fewest nodes: {min(runs, key=lambda r: r['nodes'])['label']}")


def main():
    global V_MAX, W_MAX, A_MAX, DW_MAX     # set from --v-max, --w-max, --a-max, --dw-max
    ap = argparse.ArgumentParser(description="Path search + DWA on any grid map, every search algorithm, "
                                             "with a comparison. Map: .txt 0/1 grid (top row = highest y) "
                                             "or .json {\"cells\": [[x, y], ...]}; cells are 1 m.")
    ap.add_argument("map", help=".txt grid or .json obstacle cells")
    ap.add_argument("--key", help="which map inside a .json holding several (e.g. paper_maps.json: 1 or 2)")
    ap.add_argument("--start", type=int, nargs=2, metavar=("X", "Y"), help="start cell")
    ap.add_argument("--goal", type=int, nargs=2, metavar=("X", "Y"), help="goal cell")
    ap.add_argument("--algorithms", nargs="+", choices=list(SEARCHES), default=list(SEARCHES),
                    help="waypoint methods to run (default: all five)")
    ap.add_argument("--rrt-seed", type=int, default=RRT_DEFAULTS["seed"], help="random seed of RRT* (same seed, same path)")
    ap.add_argument("--rrt-iters", type=int, default=RRT_DEFAULTS["iters"], help="RRT* iterations")
    ap.add_argument("--rrt-margin", type=float, default=RRT_DEFAULTS["margin"],
                    help="RRT* keeps this far from obstacle squares and the border (m); below 0.5 m so it "
                         "fits through a 1-cell corridor")
    ap.add_argument("--max-seg", type=float, default=RRT_DEFAULTS["max_seg"],
                    help="RRT* waypoints: after shortcutting, split segments longer than this (m)")
    ap.add_argument("--weights", choices=["original", "tuned"], default=DEFAULT_WEIGHTS)
    ap.add_argument("--reach", type=float, default=0.37, help="waypoint counts as reached within this (m)")
    ap.add_argument("--diagonal", default="only_when_no_obstacle",
                    choices=["always", "only_when_no_obstacle", "if_at_most_one_obstacle"],
                    help="diagonal rule of every search; the paper's own maps need 'always'")
    ap.add_argument("--p", type=float, default=0.001, help="tie-breaking coefficient of Eq. (9)")
    ap.add_argument("--repeats", type=int, default=50, help="timing repetitions per search (median reported)")
    ap.add_argument("--max-steps", type=int, default=common.MAX_STEPS, help="DWA steps of 0.1 s")
    ap.add_argument("--v-max", type=float, default=V_MAX, help=f"DWA largest speed (m/s), default {V_MAX} (Table 3)")
    ap.add_argument("--w-max", type=float, default=W_MAX, help=f"DWA largest angular speed (rad/s), default {W_MAX}")
    ap.add_argument("--a-max", type=float, default=A_MAX, help=f"DWA largest acceleration (m/s^2), default {A_MAX}")
    ap.add_argument("--dw-max", type=float, default=DW_MAX, help=f"DWA largest angular acceleration (rad/s^2), default {DW_MAX}")
    ap.add_argument("--out", help="output folder (default results/dwa_any_map/<map name>)")
    a = ap.parse_args()
    V_MAX, W_MAX, A_MAX, DW_MAX = a.v_max, a.w_max, a.a_max, a.dw_max

    occ, start, goal = load_map(a.map, a.key)
    height, width = occ.shape
    start = tuple(a.start or start or (0, 0))
    goal = tuple(a.goal or goal or (width - 1, height - 1))
    for label, (x, y) in (("start", start), ("goal", goal)):
        if not (0 <= x < width and 0 <= y < height):
            raise SystemExit(f"{label} {x, y} is outside the {width} x {height} map")
        if occ[y, x]:
            raise SystemExit(f"{label} {x, y} is an obstacle cell")

    name = os.path.splitext(os.path.basename(a.map))[0] + (f"_{a.key}" if a.key else "")
    tag = "" if (V_MAX, W_MAX, A_MAX, DW_MAX) == DEFAULT_KINEMATIC else f"_v{V_MAX:g}_w{W_MAX:g}_a{A_MAX:g}_dw{DW_MAX:g}"
    out = a.out or os.path.join(OUT_DIR, OUT_NAME, name + tag)
    os.makedirs(out, exist_ok=True)

    dwa.RANGE_MODE = "matlab"
    finders = algorithms(getattr(DiagonalMovement, a.diagonal), a.p)
    ob = np.column_stack(np.nonzero(occ)[::-1]).astype(float) + 0.5
    params = eval_params(a.weights)
    print(f"{name}: {width} x {height} cells, start {start}, goal {goal}, "
          f"DWA {a.weights} weights {params}, reach {a.reach}, limits [v, w, a, dw] = {kinematic()[:4]}\n")

    runs = []
    for short in a.algorithms:
        label, color = SEARCHES[short]
        wp, nodes, search_time, length = plan(short, occ, start, goal, finders, a)
        if wp is None:          # only RRT* can come back empty; the grid searches exit instead
            print(f"{label}: no path in {a.rrt_iters} iterations with margin {a.rrt_margin} m, left out "
                  f"(try --rrt-iters, a smaller --rrt-margin or another --rrt-seed)\n")
            continue
        log = dwa.run_waypoints(wp, ob, kinematic=kinematic(), evalParam=params, obstacleR=common.OBSTACLE_R,
                                reach=a.reach, max_steps=a.max_steps)
        m, bad = common.evaluate(occ, wp, ob, log, a.reach)
        r = dict(short=short, label=label, color=color, occ=occ, wp=wp, log=log, m=m, bad=bad,
                 wp_label=f"{label} waypoints",
                 nodes=nodes, length=length, search_time=search_time)
        runs.append(r)

        base = os.path.join(out, f"{name}_{short}")
        plot(r, f"{name}, {label}: {r['length']:.2f} m, {nodes} nodes\n"
                f"DWA ({a.weights} weights {params}): {common.verdict(m)}", base + ".png")
        np.savetxt(base + "_waypoints.csv", wp, delimiter=",", header="x,y", comments="", fmt="%.2f")
        np.savetxt(base + "_trajectory.csv", log, delimiter=",", header="t,x,y,yaw,v,w,target",
                   comments="", fmt="%.8g")

    if not runs:
        raise SystemExit("no method found a path")
    with open(os.path.join(out, f"{name}_summary.csv"), "w", newline="") as f:
        settings = dict(map=name, width=width, height=height, start=start, goal=goal, weights=a.weights,
                        eval_param=params, reach=a.reach, diagonal=a.diagonal, p=a.p,
                        limit_v_max=V_MAX, limit_w_max=W_MAX, limit_a_max=A_MAX, limit_dw_max=DW_MAX)
        rows = [dict(search=r["label"], path_length_m=round(r["length"], 4), expanded_nodes=r["nodes"],
                     search_time_s=f"{r['search_time']:.6f}", clean_success=clean(r["m"]), **r["m"])
                for r in runs]
        w = csv.DictWriter(f, [*settings, *rows[0]])
        w.writeheader()
        w.writerows({**settings, **row} for row in rows)

    setting = f"DWA {a.weights} weights, reach {a.reach:g} m"
    plot_overview(runs, f"{name} ({width} x {height} m): each search's path followed by DWA ({setting})",
                  os.path.join(out, f"{name}_overview.png"))
    plot_comparison(runs, f"{name}: search and DWA compared ({setting}; ✓ = goal without collision "
                          f"or leaving the map)", os.path.join(out, f"{name}_comparison.png"))
    print_table(runs)
    print("\nwritten to", out)


if __name__ == "__main__":
    main()
