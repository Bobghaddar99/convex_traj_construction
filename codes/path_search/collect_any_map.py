"""Compare results ALREADY SAVED by the other scripts for one map. Runs no planner or solver.

Reads every results/<script>/<map name>*/<map name>_summary.csv written by
    dwa_any_map.py, dwa_any_map_tuned.py, qp_any_map.py, socp_any_map.py
(folders with a suffix, e.g. grid_map_1_alpha0.9, are other settings of the same map and are
included as separate runs), and puts them in one table and one figure.

Every run keeps its own settings (weights, alpha, limits), shown in its label: runs made with
different limits are listed side by side, not silently mixed. All runs are JUDGED against one
pair of limits, --v-max/--a-max (default: the limits the QP/SOCP runs used, else 0.5 and 0.2).

What each number is
    time       QP/SOCP: total trajectory time; DWA: time to the goal (empty if it failed)
    peak |v|   QP/SOCP: exact maximum of the speed; DWA: largest commanded speed
    peak |a|   QP/SOCP: exact maximum of the acceleration VECTOR; DWA: largest |dv/dt| of the command,
               which leaves out the sideways part (v * w) of turning, so DWA's true |a| is higher
    success    reached the goal without entering an obstacle or leaving the map

Run:
    python collect_any_map.py --all              # every map with saved results + a summary over all maps
    python collect_any_map.py grid_map_1
    python collect_any_map.py grid_map_1 --v-max 0.5 --a-max 0.2
    python collect_any_map.py paper_maps_2 --map-file paper_maps.json --key 2
Output, in results/collected/<map name>/:
    collected.csv   one row per saved run
    collected.png   time, peak |v|, peak |a| of every run (red dashed: limits)
    paths.png       one map per waypoint method with every saved trajectory on it
    profiles.png    |v| and |a| against time: one row per waypoint method, every saved run, limits dashed
                    (the map file is found as results/<map>.txt or maps_violating/<map>.txt, or give --map-file)
"""
import argparse
import csv
import glob
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D

from matplotlib.patches import Rectangle

from replicate_5_1 import OUT_DIR

HERE = os.path.dirname(os.path.abspath(__file__))
SHORT = {"Dijkstra (Reference)": "dijkstra", "Euclidean Distance": "euclidean", "Manhattan Distance": "manhattan",
         "Diagonal Distance": "diagonal", "RRT*": "rrt"}       # file names of the saved trajectories

SOURCES = ["dwa_any_map", "dwa_any_map_tuned", "qp_any_map", "socp_any_map"]
METHOD_ORDER = ["Dijkstra (Reference)", "Euclidean Distance", "Manhattan Distance", "Diagonal Distance", "RRT*"]
# fixed colour per kind of trajectory (same as compare_any_map.py)
KIND_COLORS = {"QP": "#257de0", "SOCP": "#f2a600", "DWA original": "#f47230", "DWA tuned": "#00b894"}
INK, MUTED, GRID, RED = "#0b0b0b", "#52514e", "#e1e0d9", "#d03b3b"


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def read_runs(results, name):
    runs = []
    for source in SOURCES:
        for path in sorted(glob.glob(os.path.join(results, source, name + "*", name + "_summary.csv"))):
            folder = os.path.basename(os.path.dirname(path))
            suffix = folder[len(name):].lstrip("_")
            with open(path) as f:
                rows = list(csv.DictReader(f))
            for r in rows:
                if source.startswith("dwa"):
                    kind = f"DWA {r.get('weights', 'original')}"
                    limit = r.get("limit_v_max"), r.get("limit_a_max")
                    settings = f"weights {r.get('eval_param')}, DWA limits " + (
                        f"v {limit[0]}, a {limit[1]}" if limit[0] else "not recorded (older run)")
                    ok = r.get("clean_success") == "True"
                    runs.append(dict(kind=kind, source=source, suffix=suffix, settings=settings,
                                     method=r["search"], ok=ok, time_s=num(r.get("time_s")) if ok else None,
                                     peak_speed=num(r.get("v_max")), peak_acc=num(r.get("accel_abs_max")),
                                     result=("goal" if ok else "failed"), file=path))
                else:
                    kind = "QP" if source == "qp_any_map" else "SOCP"
                    alpha = r.get("alpha") or r.get("fixed_alpha") or "1"
                    settings = f"alpha {alpha}, limits v {r.get('v_max')}, a {r.get('a_max')}, v_ref {r.get('v_ref')}"
                    ok = num(r.get("time_in_obstacle_s")) == 0 and r.get("left_map") == "False"
                    runs.append(dict(kind=kind, source=source, suffix=suffix, settings=settings,
                                     method=r["method"], ok=ok, time_s=num(r.get("total_time_s")),
                                     peak_speed=num(r.get("peak_speed")), peak_acc=num(r.get("peak_acc")),
                                     result=("goal" if ok else "collision / off map"), file=path,
                                     v_limit=num(r.get("v_max")), a_limit=num(r.get("a_max"))))
    return runs


def label(run):
    return run["kind"] + (f" [{run['suffix']}]" if run["suffix"] else "") + \
        ("" if run["source"] != "dwa_any_map_tuned" else " (dwa_any_map_tuned.py)")


def faded(lab):
    """A second run of the same kind (other settings or the _tuned script) is drawn lighter."""
    return "[" in lab or "dwa_any_map_tuned" in lab


def plot(runs, methods, v_lim, a_lim, title, fname):
    labels = list(dict.fromkeys(label(r) for r in runs))
    panels = [("Time (s)", "time_s", "{:.1f}", None), ("Peak |v| (m/s)", "peak_speed", "{:.2f}", v_lim),
              ("Peak |a| (m/s²)  [DWA: |dv/dt| only]", "peak_acc", "{:.2f}", a_lim)]
    group = len(labels) + 1
    fig, axes = plt.subplots(1, 3, figsize=(17, 1.5 + 0.32 * group * len(methods) + 0.8), sharey=True)
    for ax, (heading, key, fmt, limit) in zip(axes, panels):
        values = [r[key] for r in runs if r[key] is not None]
        top = max(values + [limit or 0]) or 1
        for gi, method in enumerate(methods):
            for li, lab in enumerate(labels):
                y = -(gi * group + li)
                r = next((r for r in runs if r["method"] == method and label(r) == lab), None)
                if r is None:
                    continue
                if r[key] is None:
                    ax.text(0, y, f"  {r['result']}", va="center", fontsize=7, color=MUTED)
                    continue
                ax.barh(y, r[key], height=0.8, color=KIND_COLORS.get(r["kind"], MUTED),
                        alpha=0.45 if faded(lab) else 1.0, edgecolor="white", linewidth=1.2)
                ax.text(r[key] + 0.02 * top, y, fmt.format(r[key]) + ("" if r["ok"] else " ✗"),
                        va="center", fontsize=7, color=INK)
        if limit:
            ax.axvline(limit, c=RED, ls="--", lw=1.4)
            ax.text(limit, 1.0, f" limit {limit:g}", transform=ax.get_xaxis_transform(), color=RED, fontsize=8,
                    va="bottom")
        ax.set_xlim(0, 1.3 * top)
        ax.set_title(heading, fontsize=10, color=INK, loc="left", pad=12)
        ax.grid(axis="x", color=GRID, lw=.5)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(labelsize=8, colors=MUTED)
    axes[0].set_yticks([-(gi * group + (len(labels) - 1) / 2) for gi in range(len(methods))], methods, fontsize=9)
    handles = [Line2D([], [], color=KIND_COLORS.get(lab.split(" [")[0].split(" (")[0], MUTED), lw=7,
                      alpha=0.45 if faded(lab) else 1.0, label=lab) for lab in labels]
    fig.legend(handles=handles, loc="lower center", ncol=min(4, len(handles)), frameon=False, fontsize=8)
    fig.suptitle(title, fontsize=11)
    fig.tight_layout(rect=(0, 0.06 + 0.02 * (len(labels) // 4), 1, .93))
    fig.savefig(fname, dpi=150)
    plt.close(fig)


def load_map(name, map_file, key, results):
    """Occupancy grid occ[y, x] (1 = obstacle), or None if no map file is found."""
    candidates = [map_file] if map_file else [os.path.join(results, name + ".txt"),
                                              os.path.join(HERE, "maps_violating", name + ".txt"),
                                              os.path.join(HERE, name + ".txt")]
    for path in candidates:
        if path and os.path.exists(path):
            if path.endswith(".json"):
                import json
                data = json.load(open(path))
                data = data if "cells" in data else data[key]
                cells = np.array(data["cells"] if isinstance(data, dict) else data, int).reshape(-1, 2)
                w, h = (data.get("size") if isinstance(data, dict) else None) or (max(10, cells[:, 0].max() + 1),
                                                                                  max(10, cells[:, 1].max() + 1))
                occ = np.zeros((h, w), int)
                occ[cells[:, 1], cells[:, 0]] = 1
                return occ, path
            return np.flipud(np.loadtxt(path, dtype=int, ndmin=2)), path
    return None, None


def saved_path(run, name):
    """x, y of a run's saved trajectory (the CSV next to its summary), or None."""
    f = os.path.join(os.path.dirname(run["file"]), f"{name}_{SHORT.get(run['method'], '?')}_trajectory.csv")
    if not os.path.exists(f):
        return None
    data = np.loadtxt(f, delimiter=",", skiprows=1, ndmin=2)
    return data[:, 1:3]                     # columns t, x, y, ... in every script's trajectory file


def saved_waypoints(runs, method, name):
    """The waypoints of a method: from a DWA run (never refined), else from any run."""
    for r in sorted(runs, key=lambda r: not r["kind"].startswith("DWA")):
        if r["method"] == method:
            f = os.path.join(os.path.dirname(r["file"]), f"{name}_{SHORT.get(method, '?')}_waypoints.csv")
            if os.path.exists(f):
                return np.loadtxt(f, delimiter=",", skiprows=1, ndmin=2)
    return None


def saved_profile(run, name, occ):
    """t, |v|, |a| of a run from its saved trajectory file, or None.
    QP/SOCP files hold t, x, y, vx, vy, ax, ay. DWA files hold t, x, y, yaw, v, w: the velocity vector
    uses the yaw from before each step (as the DWA motion model) and |a| is the change of that vector
    per 0.1 s, so turning counts (unlike the |dv/dt| of its summary). A DWA run is cut where it leaves the map."""
    f = os.path.join(os.path.dirname(run["file"]), f"{name}_{SHORT.get(run['method'], '?')}_trajectory.csv")
    if not os.path.exists(f):
        return None
    d = np.loadtxt(f, delimiter=",", skiprows=1, ndmin=2)
    t = d[:, 0]
    if not run["kind"].startswith("DWA"):
        return t, np.hypot(d[:, 3], d[:, 4]), np.hypot(d[:, 5], d[:, 6])
    x, y, yaw, v = d[:, 1], d[:, 2], d[:, 3], d[:, 4]
    wp_file = os.path.join(os.path.dirname(run["file"]), f"{name}_{SHORT.get(run['method'], '?')}_waypoints.csv")
    if os.path.exists(wp_file):
        wp = np.loadtxt(wp_file, delimiter=",", skiprows=1, ndmin=2)
        yaw0 = np.arctan2(*(wp[1] - wp[0])[::-1])
    else:
        yaw0 = yaw[0]
    old_yaw = np.r_[yaw0, yaw[:-1]]
    vx, vy = v * np.cos(old_yaw), v * np.sin(old_yaw)
    dt = 0.1
    ax, ay = np.diff(np.r_[0.0, vx]) / dt, np.diff(np.r_[0.0, vy]) / dt
    n = len(t)
    if occ is not None:
        height, width = occ.shape
        out = np.flatnonzero((x < 0) | (x >= width) | (y < 0) | (y >= height))
        n = out[0] if len(out) else n
    return t[:n], np.abs(v[:n]), np.hypot(ax, ay)[:n]


def plot_profiles(runs, methods, occ, name, v_lim, a_lim, title, fname):
    labels = list(dict.fromkeys(label(r) for r in runs))
    fig, axes = plt.subplots(len(methods), 2, figsize=(15, 2.7 * len(methods) + 1.4), squeeze=False)
    for row, method in zip(axes, methods):
        for lab in labels:
            r = next((r for r in runs if r["method"] == method and label(r) == lab), None)
            prof = saved_profile(r, name, occ) if r else None
            if prof is None:
                continue
            t, speed, acc = prof
            style = dict(c=KIND_COLORS.get(r["kind"], MUTED), ls="--" if faded(lab) else "-",
                         lw=1.6 if r["kind"] in ("QP", "SOCP") else 0.9, alpha=0.7 if faded(lab) else 1.0)
            row[0].plot(t, speed, **style)
            row[1].plot(t, acc, **style)
        for ax, limit, unit in ((row[0], v_lim, "|v| (m/s)"), (row[1], a_lim, "|a| (m/s²)")):
            ax.axhline(limit, c=RED, ls="--", lw=1.4)
            ax.annotate(f"limit {limit:g}", (1, limit), xycoords=("axes fraction", "data"), xytext=(-4, 4),
                        textcoords="offset points", ha="right", fontsize=8, color=RED)
            ax.set_ylabel(f"{method}\n{unit}", fontsize=8)
            ax.grid(color=GRID, lw=.5)
            ax.set_axisbelow(True)
            ax.spines[["top", "right"]].set_visible(False)
            ax.tick_params(labelsize=8, colors=MUTED)
    for ax in axes[-1]:
        ax.set_xlabel("time (s)")
    axes[0][0].set_title("Speed", fontsize=10)
    axes[0][1].set_title("Acceleration (vector norm; DWA includes turning)", fontsize=10)
    handles = [Line2D([], [], color=KIND_COLORS.get(lab.split(" [")[0].split(" (")[0], MUTED),
                      lw=1.0 if faded(lab) else 2, ls="--" if faded(lab) else "-", label=lab) for lab in labels]
    handles.append(Line2D([], [], color=RED, ls="--", lw=1.4, label="limit"))
    fig.legend(handles=handles, loc="lower center", ncol=min(5, len(handles)), frameon=False, fontsize=8)
    fig.suptitle(title, fontsize=11)
    fig.tight_layout(rect=(0, .05, 1, .95))
    fig.savefig(fname, dpi=150)
    plt.close(fig)


def plot_paths(runs, methods, occ, name, title, fname):
    labels = list(dict.fromkeys(label(r) for r in runs))
    cols = min(3, len(methods))
    rows = -(-len(methods) // cols)
    fig, axes = plt.subplots(rows, cols, figsize=(5.4 * cols, 5.6 * rows + 1.2), squeeze=False)
    for ax in axes.flat[len(methods):]:
        ax.axis("off")
    for ax, method in zip(axes.flat, methods):
        if occ is not None:
            height, width = occ.shape
            for cy, cx in zip(*np.nonzero(occ)):
                ax.add_patch(Rectangle((cx + .04, cy + .04), .92, .92, color="#1baf7a", alpha=.5, lw=0))
            ax.add_patch(Rectangle((0, 0), width, height, fill=False, ec=MUTED, lw=1))
            ax.set_xlim(-.2, width + .2)
            ax.set_ylim(-.2, height + .2)
        wp = saved_waypoints(runs, method, name)
        if wp is not None:
            ax.plot(*wp.T, "o", mfc="none", mec=INK, ms=5, zorder=5)
            ax.plot(*wp[0], "*", c="#2a78d6", ms=14, zorder=6)
            ax.plot(*wp[-1], "*", c=INK, ms=14, zorder=6)
        for lab in labels:
            r = next((r for r in runs if r["method"] == method and label(r) == lab), None)
            xy = saved_path(r, name) if r else None
            if xy is None:
                continue
            ax.plot(*xy.T, c=KIND_COLORS.get(r["kind"], MUTED), lw=1.0 if faded(lab) else 1.8,
                    ls="--" if faded(lab) else "-", alpha=0.8 if faded(lab) else 1.0,
                    zorder=4 if r["kind"] in ("QP", "SOCP") else 3)
        ax.set_aspect("equal")
        ax.grid(color=GRID, lw=.5)
        ax.set_axisbelow(True)
        ax.tick_params(labelsize=8, colors=MUTED)
        ax.set_title(method, fontsize=10, color=INK)
    handles = [Line2D([], [], color=KIND_COLORS.get(lab.split(" [")[0].split(" (")[0], MUTED),
                      lw=1.0 if faded(lab) else 2, ls="--" if faded(lab) else "-", label=lab) for lab in labels]
    handles.append(Line2D([], [], ls="", marker="o", mfc="none", mec=INK, label="waypoints"))
    fig.legend(handles=handles, loc="lower center", ncol=min(5, len(handles)), frameon=False, fontsize=8)
    fig.suptitle(title, fontsize=11)
    fig.tight_layout(rect=(0, .06, 1, .94), h_pad=5)
    fig.savefig(fname, dpi=150)
    plt.close(fig)


def find_maps(results):
    """Every map name that has saved results: from the <map>_summary.csv file names."""
    names = set()
    for source in SOURCES:
        for path in glob.glob(os.path.join(results, source, "*", "*_summary.csv")):
            names.add(os.path.basename(path)[:-len("_summary.csv")])
    return sorted(names)


def auto_map_file(name):
    """Map file and key for names made from .json maps (paper_maps_2, fig9_map), else (None, None)."""
    if name.startswith("paper_maps_"):
        return os.path.join(HERE, "paper_maps.json"), name[len("paper_maps_"):]
    if name == "fig9_map":
        return os.path.join(HERE, "fig9_map.json"), None
    return None, None


def collect(name, a, map_file=None, key=None, quiet=False):
    """Table, bar figure and paths figure for one map. Returns its runs (with within_limits set)."""
    runs = read_runs(a.results, name)
    if not runs:
        raise SystemExit(f"no saved results for {name!r} under {a.results}/{{{','.join(SOURCES)}}}")
    limits = [(r["v_limit"], r["a_limit"]) for r in runs if r.get("v_limit")]
    v_lim = a.v_max or (max(set(limits), key=limits.count)[0] if limits else 0.5)
    a_lim = a.a_max or (max(set(limits), key=limits.count)[1] if limits else 0.2)
    for r in runs:
        r["map"], r["v_judge"], r["a_judge"] = name, v_lim, a_lim
        r["within_limits"] = (r["peak_speed"] is not None and r["peak_acc"] is not None
                              and r["peak_speed"] <= 1.01 * v_lim and r["peak_acc"] <= 1.01 * a_lim)
    methods = [m for m in METHOD_ORDER if any(r["method"] == m for r in runs)]

    out = os.path.join(a.results, "collected", name)
    os.makedirs(out, exist_ok=True)
    fields = ["method", "kind", "source", "suffix", "settings", "ok", "within_limits", "time_s", "peak_speed",
              "peak_acc", "file"]
    with open(os.path.join(out, "collected.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(sorted(runs, key=lambda r: (METHOD_ORDER.index(r["method"]), label(r))))

    print(f"{name}: {len(runs)} saved runs; judged against |v| <= {v_lim:g} m/s, |a| <= {a_lim:g} m/s^2")
    if not quiet:
        print("\nruns found:")
        for lab in dict.fromkeys(label(r) for r in runs):
            r = next(r for r in runs if label(r) == lab)
            print(f"  {lab:<44} {r['settings']}\n  {'':<44} {os.path.relpath(r['file'], a.results)}")
        print(f"\n{'method':<22} {'run':<44} {'goal':>5} {'limits':>7} {'time s':>8} {'|v|':>6} {'|a|':>6}")
        for m in methods:
            for r in sorted((r for r in runs if r["method"] == m), key=label):
                t = "-" if r["time_s"] is None else f"{r['time_s']:.1f}"
                print(f"{m:<22} {label(r):<44} {'yes' if r['ok'] else 'no':>5} "
                      f"{'ok' if r['within_limits'] else 'OVER':>7} {t:>8} {r['peak_speed'] or 0:>6.2f} "
                      f"{r['peak_acc'] or 0:>6.2f}")
    plot(runs, methods, v_lim, a_lim,
         f"{name}: saved results compared (red dashed: |v| ≤ {v_lim:g}, |a| ≤ {a_lim:g}; ✗ = failed or collided)",
         os.path.join(out, "collected.png"))
    occ, map_path = load_map(name, map_file, key, a.results)
    if not quiet or occ is None:
        print("  paths figure: " + (f"map from {map_path}" if occ is not None else
                                    "no map file found (give --map-file), drawn without obstacles"))
    plot_paths(runs, methods, occ, name, f"{name}: every saved trajectory on each waypoint method's path "
               "(dashed: a second run of the same kind)", os.path.join(out, "paths.png"))
    plot_profiles(runs, methods, occ, name, v_lim, a_lim,
                  f"{name}: speed and acceleration of every saved run (red dashed: limits; DWA cut where it leaves the map)",
                  os.path.join(out, "profiles.png"))
    print(f"  written to {out}")
    return runs


def overall(all_runs, out):
    """One row per kind of run over every map and waypoint method; table, CSV and figure."""
    rows = []
    for lab in dict.fromkeys(label(r) for r in all_runs):
        rs = [r for r in all_runs if label(r) == lab]
        ok = [r for r in rs if r["ok"]]
        times = [r["time_s"] for r in ok if r["time_s"] is not None]
        rows.append(dict(run=lab, kind=rs[0]["kind"], maps=len({r["map"] for r in rs}), runs=len(rs),
                         goal_pct=round(100 * len(ok) / len(rs), 1),
                         within_limits_pct=round(100 * sum(r["within_limits"] for r in rs) / len(rs), 1),
                         both_pct=round(100 * sum(r["ok"] and r["within_limits"] for r in rs) / len(rs), 1),
                         mean_time_s=round(float(np.mean(times)), 2) if times else None,
                         mean_peak_speed=round(float(np.mean([r["peak_speed"] for r in rs if r["peak_speed"]])), 3),
                         mean_peak_acc=round(float(np.mean([r["peak_acc"] for r in rs if r["peak_acc"]])), 3)))
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    with open(os.path.join(out, "all_runs.csv"), "w", newline="") as f:
        fields = ["map", "method", "kind", "source", "suffix", "settings", "ok", "within_limits", "v_judge",
                  "a_judge", "time_s", "peak_speed", "peak_acc", "file"]
        w = csv.DictWriter(f, fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(all_runs)

    head = f"{'run':<44} {'maps':>4} {'runs':>4} {'goal':>6} {'limits':>7} {'both':>6} {'mean time':>10} {'|v|':>6} {'|a|':>6}"
    print("\nALL MAPS\n" + head + "\n" + "-" * len(head))
    for r in rows:
        mt = "-" if r["mean_time_s"] is None else f"{r['mean_time_s']:.1f} s"
        print(f"{r['run']:<44} {r['maps']:>4} {r['runs']:>4} {r['goal_pct']:>5.0f}% {r['within_limits_pct']:>6.0f}% "
              f"{r['both_pct']:>5.0f}% {mt:>10} {r['mean_peak_speed']:>6.2f} {r['mean_peak_acc']:>6.2f}")

    panels = [("Reaches the goal %", "goal_pct", "{:.0f}%"), ("Within the limits %", "within_limits_pct", "{:.0f}%"),
              ("Mean time, successful runs (s)", "mean_time_s", "{:.1f}")]
    fig, axes = plt.subplots(1, 3, figsize=(16, 1.6 + 0.55 * len(rows)), sharey=True)
    y = np.arange(len(rows))[::-1]
    for ax, (heading, key, fmt) in zip(axes, panels):
        values = [r[key] for r in rows if r[key] is not None]
        top = 100 if key.endswith("pct") else (max(values) if values else 1)
        for yi, r in zip(y, rows):
            if r[key] is None:
                ax.text(0, yi, "  no successful run", va="center", fontsize=8, color=MUTED)
                continue
            ax.barh(yi, r[key], height=0.62, color=KIND_COLORS.get(r["kind"], MUTED),
                    alpha=0.45 if faded(r["run"]) else 1.0, edgecolor="white", linewidth=1.5)
            ax.text(r[key] + 0.02 * top, yi, fmt.format(r[key]), va="center", fontsize=9, color=INK)
        ax.set_xlim(0, 1.2 * top)
        ax.set_title(heading, fontsize=10, color=INK, loc="left")
        ax.grid(axis="x", color=GRID, lw=.5)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(labelsize=8, colors=MUTED)
    axes[0].set_yticks(y, [f"{r['run']}  ({r['runs']} runs)" for r in rows], fontsize=8)
    maps = sorted({r["map"] for r in all_runs})
    fig.suptitle(f"All saved results: {len(maps)} maps ({', '.join(maps)}); each map judged by its own limits",
                 fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, .92))
    fig.savefig(os.path.join(out, "summary.png"), dpi=150)
    plt.close(fig)
    print(f"\nwritten to {out}")


def main():
    ap = argparse.ArgumentParser(description="Compare saved results of the *_any_map.py scripts: one map, or --all.")
    ap.add_argument("map", nargs="?", help="map name as in the result folders, e.g. grid_map_1 (or use --all)")
    ap.add_argument("--all", action="store_true", help="every map that has saved results, plus a summary over all")
    ap.add_argument("--results", default=OUT_DIR, help="results folder (default: path_search/results)")
    ap.add_argument("--v-max", type=float, help="judge every run against this speed limit")
    ap.add_argument("--a-max", type=float, help="judge every run against this acceleration limit")
    ap.add_argument("--map-file", help="map for the paths figure (default: results/<map>.txt or maps_violating/<map>.txt)")
    ap.add_argument("--key", help="which map inside a .json map file holding several (e.g. paper_maps.json: 2)")
    a = ap.parse_args()

    if a.all:
        names = find_maps(a.results)
        if not names:
            raise SystemExit(f"no saved results under {a.results}/{{{','.join(SOURCES)}}}")
        print(f"{len(names)} maps with saved results: {', '.join(names)}\n")
        all_runs = []
        for name in names:
            map_file, key = auto_map_file(name)
            all_runs += collect(name, a, map_file, key, quiet=True)
        overall(all_runs, os.path.join(a.results, "collected", "all"))
    elif a.map:
        map_file, key = (a.map_file, a.key) if a.map_file else auto_map_file(a.map)
        collect(a.map, a, map_file, key)
    else:
        ap.error("give a map name, or --all")


if __name__ == "__main__":
    main()
