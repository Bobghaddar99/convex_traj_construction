"""OSQP with different accuracies (eps) and step caps (max_iter), measured against its most accurate setting.

The QP (the paper's, unchanged) is solved with --qp-solver osqp-only: OSQP only, and its result is kept even
when it stops at max_iter ("user_limit"), so what each setting really gives is visible.
    osqp_1e-3_4000      OSQP's own defaults (most likely the paper's: it names OSQP but no settings)
    osqp_1e-5_10000     cvxpy's defaults for OSQP
    osqp_1e-7_100000
    osqp_1e-9_400000    the most accurate setting: the reference the others are measured against
    osqp_1e-9_2000      very accurate target, very few steps
Cases: path map grid_map_1 (all 5 planners) and the house SLAM map (Diagonal A* and RRT*, goals A, B, C).

Run (conda python):  python run_osqp_tests.py          (about 4 minutes)
                     python run_osqp_tests.py --plot-only
Output here: <config>/path, <config>/house (the usual qp_any_map / qp_house output),
    summary.csv                      every trajectory: status, OSQP steps, solve time, peaks, deviation from the reference
    paths_path_<planner>.png, paths_house_<planner>_<goal>.png
        map with every configuration's path, the label giving its settings, status, steps, solve time and
        largest distance from the reference path; speed against time; distance from the reference against time
    summary.png                      steps, solve time, deviation and peak |a| per configuration
    all_cases.png                    every case in one figure: path (limits broken in red), speed, acceleration
"""
import argparse
import csv
import os
import subprocess
import sys
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
CODES = os.path.dirname(os.path.dirname(HERE))
PATH = os.path.join(CODES, "path_search")
NAV2 = os.path.join(CODES, "turtlebot3_house_slam", "nav2")
PLANS = os.path.join(os.path.dirname(HERE), "plans")          # planned once by ../run_tests.py
GRID_MAP = os.path.join(PATH, "results", "grid_map_1.txt")

# ======================================================================================================
# EDIT HERE: one line per test. Every test runs OSQP alone (--qp-solver osqp-only), so what each setting
# really gives is visible, even when OSQP stops at its step cap.
#   osqp_eps        OSQP accuracy
#   osqp_max_iter   OSQP step cap
#   note            optional text for the figure legend
# REFERENCE: the test every path is compared with (Δ in the figures): the most accurate one.
# To add a test: add a line, then run only it with   python run_osqp_tests.py --configs <name>
# ======================================================================================================
TESTS = {
    "osqp_1e-3_4000":   dict(osqp_eps=1e-3, osqp_max_iter=4000, note="OSQP defaults"),
    "osqp_1e-5_10000":  dict(osqp_eps=1e-5, osqp_max_iter=10000, note="cvxpy defaults"),
    "osqp_1e-7_100000": dict(osqp_eps=1e-7, osqp_max_iter=100000),
    "osqp_1e-9_400000": dict(osqp_eps=1e-9, osqp_max_iter=400000),
    "osqp_1e-9_2000":   dict(osqp_eps=1e-9, osqp_max_iter=2000),
    "osqp_1e-9_500":    dict(osqp_eps=1e-9, osqp_max_iter=500),
    "osqp_1e-9_20000":  dict(osqp_eps=1e-9, osqp_max_iter=20000),
}
REFERENCE = "osqp_1e-9_400000"
# ------------------------------------------------------------------------------------------------------
# Built from TESTS: nothing to edit below.
OPTION = dict(osqp_eps="--osqp-eps", osqp_max_iter="--osqp-max-iter")
NICE = dict(osqp_eps="OSQP ε", osqp_max_iter="steps")
PALETTE = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#6a4ce2", "#008a17", "#9c6b30", "#7d7d7d",
           "#4fb3d9", "#c45ab3", "#8fbc3f"]
LINESTYLES = ["--", "-.", ":", (0, (5, 2, 1, 2)), (0, (3, 1)), (0, (1, 1))]


def _settings(s):
    return {k: v for k, v in s.items() if k != "note"}


CONFIGS = {name: ["--qp-solver", "osqp-only"] + [x for k, v in _settings(s).items() for x in (OPTION[k], f"{v:g}")] for name, s in TESTS.items()}
REF = REFERENCE
LABELS = {name: (f"{name} (reference)" if name == REF else name)
          + (": " + ", ".join(f"{NICE[k]} {v:g}" for k, v in _settings(s).items()) if _settings(s) else ": the defaults")
          + (f" ({s['note']})" if s.get("note") else "") for name, s in TESTS.items()}
_others = [n for n in TESTS if n != REF]
COLORS = {REF: "#0b0b0b", **{n: PALETTE[i % len(PALETTE)] for i, n in enumerate(_others)}}
STYLES = {REF: "-", **{n: LINESTYLES[i % len(LINESTYLES)] for i, n in enumerate(_others)}}
ONLY = None
NAMES = {"dijkstra": "Dijkstra (Reference)", "euclidean": "Euclidean Distance", "manhattan": "Manhattan Distance",
         "diagonal": "Diagonal Distance", "rrt": "RRT*"}
HOUSE_METHODS = ["diagonal", "rrt"]
V_LIM, A_LIM, RED = 0.5, 0.2, "#d03b3b"


def run_all():
    if not os.path.isdir(PLANS):
        sys.exit(f"{PLANS} missing: run ../run_tests.py first (it plans the house waypoints)")
    for cfg, args in CONFIGS.items():
        if ONLY and cfg not in ONLY:
            continue
        for part, cwd, cmd in (
                ("path", PATH, ["qp_any_map.py", GRID_MAP, "--repeats", "1"]),
                ("house", NAV2, ["qp_house.py", "--plans", PLANS, "--algorithms", *HOUSE_METHODS])):
            out = os.path.join(HERE, cfg, part)
            os.makedirs(out, exist_ok=True)
            t0 = time.perf_counter()
            with open(os.path.join(out, "command.txt"), "w") as f:      # the settings of this run, exactly
                f.write(f"config: {cfg}\nsettings: {' '.join(args) or '(the defaults at the top of the script)'}\n"
                        f"command (run in {cwd}):\n  python {' '.join(cmd + args)} --out {out}\n")
            with open(os.path.join(out, "run.log"), "w") as f:
                rc = subprocess.run([sys.executable, *cmd, *args, "--out", out], cwd=cwd, stdout=f,
                                    stderr=subprocess.STDOUT).returncode
            print(f"{cfg:<18} {part:<6} {'ok' if rc == 0 else 'FAILED, see run.log':<20} "
                  f"{time.perf_counter() - t0:6.1f} s", flush=True)


def load(cfg, part, method, goal):
    folder = os.path.join(HERE, cfg, part)
    if part == "path":
        traj = os.path.join(folder, f"grid_map_1_{method}_trajectory.csv")
        summ = os.path.join(folder, "grid_map_1_summary.csv")
    else:
        traj = os.path.join(folder, method, f"{goal}_trajectory.csv")
        summ = os.path.join(folder, "summary.csv")
    if not (os.path.exists(traj) and os.path.exists(summ)):
        return None
    row = next((r for r in csv.DictReader(open(summ)) if r["method"] == NAMES[method]
                and (part == "path" or r["goal"] == goal)), None)
    if row is None:
        return None
    d = np.loadtxt(traj, delimiter=",", skiprows=1, ndmin=2)
    return dict(t=d[:, 0], pos=d[:, 1:3], speed=np.hypot(d[:, 3], d[:, 4]), acc=np.hypot(d[:, 5], d[:, 6]),
                status=row["solver_status"], steps=row.get("solver_iterations", ""), ms=float(row["solve_time_ms"]),
                peak_acc=float(row["peak_acc"]), total=float(row["total_time_s"]))


def background(ax, part):
    if part == "path":
        occ = np.flipud(np.loadtxt(GRID_MAP, dtype=int))
        for cy, cx in zip(*np.nonzero(occ)):
            ax.add_patch(Rectangle((cx + .04, cy + .04), .92, .92, color="#1baf7a", alpha=.4, lw=0))
    else:
        sys.path.insert(0, NAV2)
        import plan_house as ph
        img, res, (ox, oy) = ph.load_map(os.path.join(ph.ROOT, "maps", "turtlebot3_house.yaml"))
        ax.imshow(img, cmap="gray", vmin=0, vmax=255, interpolation="nearest",
                  extent=[ox, ox + img.shape[1] * res, oy, oy + img.shape[0] * res])


def plot_case(part, method, goal, rows):
    data = {c: load(c, part, method, goal) for c in CONFIGS}
    data = {c: d for c, d in data.items() if d is not None}
    ref = data.get(REF)
    if ref is None:
        return
    fig, (ax_map, ax_v, ax_a) = plt.subplots(1, 3, figsize=(21, 10.5), gridspec_kw=dict(width_ratios=[1.2, 1, 1]))
    background(ax_map, part)
    for c, d in data.items():
        n = min(len(d["pos"]), len(ref["pos"]))                 # same segment times: compare at the same t
        dev = np.hypot(*(d["pos"][:n] - ref["pos"][:n]).T)
        over_v, over_a = d["speed"] > V_LIM, d["acc"] > A_LIM   # where this setting breaks a limit
        breaks = []
        if over_v.any():
            breaks.append(f"|v| +{100 * (d['speed'].max() / V_LIM - 1):.0f}%")
        if over_a.any():
            breaks.append(f"|a| +{100 * (d['acc'].max() / A_LIM - 1):.0f}% "
                          f"({100 * over_a.mean():.0f}% of the time)")
        label = (f"{LABELS[c]}\n   {d['status']}, {d['steps']} steps, {d['ms']:,.0f} ms, Δ {100 * dev.max():.4f} cm\n"
                 f"   BREAKS: {', '.join(breaks)}" if breaks else
                 f"{LABELS[c]}\n   {d['status']}, {d['steps']} steps, {d['ms']:,.0f} ms, Δ {100 * dev.max():.4f} cm\n"
                 f"   within the limits")
        kw = dict(c=COLORS[c], ls=STYLES[c], lw=2.2 if c == REF else 1.5)
        ax_map.plot(*d["pos"].T, label=label, **kw)
        ax_v.plot(d["t"], d["speed"], **kw)
        ax_a.plot(d["t"], d["acc"], **kw)
        if c == REF:                                            # all settings break the same places: mark them once
            ax_map.scatter(*d["pos"][over_a | over_v].T, s=10, c=RED, marker="x", zorder=6, lw=1,
                           label="where |a| > 0.2 or |v| > 0.5")
            ax_v.scatter(d["t"][over_v], d["speed"][over_v], s=6, c=RED, zorder=6)
            ax_a.scatter(d["t"][over_a], d["acc"][over_a], s=6, c=RED, zorder=6)
        rows.append(dict(part=part, goal=goal, method=NAMES[method], config=c, status=d["status"], steps=d["steps"],
                         solve_time_ms=d["ms"], max_deviation_cm=round(100 * dev.max(), 6), peak_acc=d["peak_acc"],
                         peak_speed=round(float(d["speed"].max()), 4), total_time_s=d["total"],
                         time_over_a_pct=round(100 * over_a.mean(), 1), breaks_limit=bool(over_a.any() or over_v.any())))
    pts = np.vstack([d["pos"] for d in data.values()])
    lo, hi = pts.min(axis=0) - .5, pts.max(axis=0) + .5
    ax_map.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), aspect="equal")
    handles, labels = ax_map.get_legend_handles_labels()           # under all three plots, three per row
    fig.legend(handles, labels, loc="lower center", ncol=3, fontsize=8, frameon=False, handlelength=3)
    ax_map.set_title("path of every setting (red x: where the limits are broken; label: status, steps, solve time, "
                     "distance from the reference, limits)", fontsize=8.2, loc="left")
    for ax, lim, unit, name in ((ax_v, V_LIM, "|v| (m/s)", "speed"), (ax_a, A_LIM, "|a| (m/s²)", "acceleration")):
        ax.axhline(lim, c=RED, ls="--", lw=1.4)
        ax.annotate(f"limit {lim:g}", (1, lim), xycoords=("axes fraction", "data"), xytext=(-4, 4),
                    textcoords="offset points", ha="right", fontsize=8, color=RED)
        ax.set(xlabel="time (s)", ylabel=unit)
        ax.set_title(f"{name} of every setting (red dots: above the limit)", fontsize=9, loc="left")
        ax.grid(color="#e1e0d9", lw=.5)
        ax.spines[["top", "right"]].set_visible(False)
    where = "path map grid_map_1" if part == "path" else f"house, goal {goal.split('_')[0]}"
    fig.suptitle(f"OSQP settings: QP on {NAMES[method]} waypoints, {where}", fontsize=12)
    fig.tight_layout(rect=(0, .2, 1, .95))
    name = f"paths_path_{method}.png" if part == "path" else f"paths_house_{method}_{goal.split('_')[0]}.png"
    fig.savefig(os.path.join(HERE, name), dpi=115)
    plt.close(fig)


def plot_all(cases):
    """Every case in one figure: one row per case with its map (red x: limits broken), speed and acceleration
    of every OSQP setting; the row title gives how far the settings differ and how much the limit is broken."""
    fig, axes = plt.subplots(len(cases), 3, figsize=(20, 3.1 * len(cases) + 1.6),
                             gridspec_kw=dict(width_ratios=[0.8, 1, 1]), squeeze=False)
    for row, (part, method, goal) in zip(axes, cases):
        ax_map, ax_v, ax_a = row
        data = {c: load(c, part, method, goal) for c in CONFIGS}
        data = {c: d for c, d in data.items() if d is not None}
        ref = data.get(REF)
        if ref is None:
            for ax in row:
                ax.axis("off")
            continue
        background(ax_map, part)
        devs = []
        for c, d in data.items():
            kw = dict(c=COLORS[c], ls=STYLES[c], lw=1.9 if c == REF else 1.2)
            ax_map.plot(*d["pos"].T, **kw)
            ax_v.plot(d["t"], d["speed"], **kw)
            ax_a.plot(d["t"], d["acc"], **kw)
            n = min(len(d["pos"]), len(ref["pos"]))
            devs.append(np.hypot(*(d["pos"][:n] - ref["pos"][:n]).T).max())
        over_v, over_a = ref["speed"] > V_LIM, ref["acc"] > A_LIM
        ax_map.scatter(*ref["pos"][over_a | over_v].T, s=6, c=RED, marker="x", zorder=6, lw=.8)
        ax_v.scatter(ref["t"][over_v], ref["speed"][over_v], s=4, c=RED, zorder=6)
        ax_a.scatter(ref["t"][over_a], ref["acc"][over_a], s=4, c=RED, zorder=6)
        pts = np.vstack([d["pos"] for d in data.values()])
        lo, hi = pts.min(axis=0) - .4, pts.max(axis=0) + .4
        ax_map.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), aspect="equal")
        ax_map.tick_params(labelsize=6)
        where = "path map" if part == "path" else f"house {goal.split('_')[0]}"
        ax_map.set_title(f"{where}: {NAMES[method]}", fontsize=9, loc="left")
        verdict = ("within the limits" if not (over_a.any() or over_v.any()) else
                   f"BREAKS |a| +{100 * (ref['acc'].max() / A_LIM - 1):.0f}% ({100 * over_a.mean():.0f}% of the time)"
                   + (f", |v| +{100 * (ref['speed'].max() / V_LIM - 1):.0f}%" if over_v.any() else ""))
        steps = "  ".join(f"{c.split('_', 1)[1]}: {d['steps']} st, {d['ms']:,.0f} ms" for c, d in data.items())
        ax_v.set_title(f"settings differ by at most {1e4 * max(devs):.2f} µm  |  every setting: {verdict}",
                       fontsize=8, loc="left")
        ax_a.set_title(steps, fontsize=6.6, loc="left")
        for ax, lim, unit in ((ax_v, V_LIM, "|v| (m/s)"), (ax_a, A_LIM, "|a| (m/s²)")):
            ax.axhline(lim, c=RED, ls="--", lw=1.2)
            ax.set_ylabel(unit, fontsize=8)
            ax.grid(color="#e1e0d9", lw=.5)
            ax.spines[["top", "right"]].set_visible(False)
            ax.tick_params(labelsize=7)
    for ax in axes[-1][1:]:
        ax.set_xlabel("time (s)")
    from matplotlib.lines import Line2D
    handles = [Line2D([], [], c=COLORS[c], ls=STYLES[c], lw=2, label=LABELS[c]) for c in CONFIGS] + \
              [Line2D([], [], c=RED, ls="--", lw=1.2, label="limit (0.5 m/s, 0.2 m/s²)"),
               Line2D([], [], c=RED, ls="", marker="x", label="limit broken (|a| > 0.2 or |v| > 0.5)")]
    fig.legend(handles=handles, loc="lower center", ncol=4, fontsize=9, frameon=False)
    fig.suptitle("Every case, every OSQP setting: path, speed and acceleration (st = OSQP steps)", fontsize=13)
    fig.tight_layout(rect=(0, .025, 1, .985))
    fig.savefig(os.path.join(HERE, "all_cases.png"), dpi=100)
    plt.close(fig)


def plot_summary(rows):
    panels = [("OSQP steps", "steps"), ("Solve time (ms)", "solve_time_ms"),
              ("Largest distance from the reference (cm)", "max_deviation_cm"), ("Peak |a| (m/s²)", "peak_acc")]
    parts = [("path", "path map (5 planners)"), ("house", "house (2 planners x 3 goals)")]
    fig, axes = plt.subplots(2, 4, figsize=(20, 8.5))
    for row, (part, title) in zip(axes, parts):
        for ax, (head, key) in zip(row, panels):
            for i, c in enumerate(CONFIGS):
                vals = [float(r[key]) for r in rows if r["part"] == part and r["config"] == c and r[key] != ""]
                if not vals or (key == "max_deviation_cm" and c == REF):
                    continue
                y = len(CONFIGS) - 1 - i
                ax.scatter(vals, [y] * len(vals), color=COLORS[c], s=28, zorder=3)
                ax.plot([min(vals), max(vals)], [y, y], color=COLORS[c], lw=3, alpha=.4)
            vals_all = [float(r[key]) for r in rows if r["part"] == part and r[key] not in ("", 0, 0.0)
                        and float(r[key]) > 0]
            if key != "peak_acc" and vals_all and max(vals_all) / min(vals_all) > 20:
                ax.set_xscale("log")
            ax.set_yticks(range(len(CONFIGS)), [LABELS[c] for c in reversed(list(CONFIGS))], fontsize=7)
            ax.set_title(f"{title}: {head}", fontsize=9, loc="left")
            ax.grid(color="#e1e0d9", lw=.5, which="both")
            ax.spines[["top", "right"]].set_visible(False)
        for ax in row[1:]:
            ax.tick_params(labelleft=False)
    fig.suptitle("OSQP accuracy (ε) and step cap (max_iter): one dot per trajectory, bar = range", fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(os.path.join(HERE, "summary.png"), dpi=120)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plot-only", action="store_true", help="only redraw from saved results")
    ap.add_argument("--configs", nargs="+", help="run only these configurations (all are plotted)")
    a = ap.parse_args()
    global ONLY
    ONLY = a.configs
    if not a.plot_only:
        run_all()
    rows = []
    for method in NAMES:
        plot_case("path", method, None, rows)
    for method in HOUSE_METHODS:
        for goal in ("A_south_west_room", "B_middle_room", "C_south_east_room"):
            plot_case("house", method, goal, rows)
    with open(os.path.join(HERE, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    plot_summary(rows)
    plot_all([("path", m, None) for m in NAMES] +
             [("house", m, g) for m in HOUSE_METHODS for g in ("A_south_west_room", "B_middle_room", "C_south_east_room")])
    print(f"\n{'part':<6} {'config':<18} {'status (count)':<34} {'steps':>16} {'solve ms':>18} {'max Δ cm':>10}")
    for part in ("path", "house"):
        for c in CONFIGS:
            rs = [r for r in rows if r["part"] == part and r["config"] == c]
            if not rs:
                continue
            st = ", ".join(f"{s} {sum(r['status'] == s for r in rs)}" for s in sorted({r["status"] for r in rs}))
            steps = [int(r["steps"]) for r in rs if str(r["steps"]).isdigit()]
            ms = [r["solve_time_ms"] for r in rs]
            print(f"{part:<6} {c:<18} {st:<34} {min(steps):>7}-{max(steps):<8} {min(ms):>8.0f}-{max(ms):<9.0f} "
                  f"{max(r['max_deviation_cm'] for r in rs):>10.3f}")
    print("written to", HERE)


if __name__ == "__main__":
    main()
