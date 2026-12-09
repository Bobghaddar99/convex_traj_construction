"""SOCP with different solver and SOCP settings, on the path map and the house; all cases in one figure.

The SOCP (socp_any_map.py / socp_house.py, unchanged) is run with these settings (path_search/solver_settings.py):
    default          solver tolerance 1e-8, 20 samples per segment, alpha tolerance 1e-3   (the reference)
    tol_1e-4         solver tolerance 1e-4         only when the solver stops: same problem
    tol_1e-10        solver tolerance 1e-10        same problem
    samples_10       ||v||, ||a|| checked at 10 points per segment     a different problem (fewer constraints)
    samples_40       40 points per segment                              a different problem (more constraints)
    alphatol_1e-2    bisection on alpha stops at a bracket of 0.01      a different alpha
    alphatol_1e-5    bisection stops at 1e-5                            a slightly different alpha
    maxiter_20/12/8  at most 20 / 12 / 8 solver steps per SOCP solve: a solve cut off counts as infeasible in
                     the bisection, so alpha can only grow (slower) or no alpha is found at all
Cases: path map grid_map_1 (all 5 planners) and the house (Diagonal A* and RRT*, goals A, B, C).

Run (conda python):  python run_socp_tests.py            (about 3 minutes)
                     python run_socp_tests.py --plot-only
Output here: <config>/path, <config>/house, summary.csv, summary.png and
    all_cases.png    every case in one figure: path (limits broken in red), speed, acceleration of every setting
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
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
CODES = os.path.dirname(os.path.dirname(HERE))
PATH = os.path.join(CODES, "path_search")
NAV2 = os.path.join(CODES, "turtlebot3_house_slam", "nav2")
PLANS = os.path.join(os.path.dirname(HERE), "plans")
GRID_MAP = os.path.join(PATH, "results", "grid_map_1.txt")

# ======================================================================================================
# EDIT HERE: one line per test, with only the settings that differ from the defaults at the top of
# socp_any_map.py / socp_house.py (SOCP_TOL 1e-8, SAMPLES 20, ALPHA_TOL 1e-3, SOCP_MAX_ITER 200).
#   socp_tol        solver accuracy
#   samples         points per segment where ||v|| and ||a|| are constrained
#   alpha_tol       the bisection on alpha stops when its bracket is narrower than this
#   socp_max_iter   solver steps per SOCP solve
#   note            optional text for the figure legend
# The first test is the reference: every path is compared with it (Δ in the figures).
# To add a test: add a line, then run only it with   python run_socp_tests.py --configs <name>
# ======================================================================================================
TESTS = {
    "default":       dict(),
    "tol_1e-4":      dict(socp_tol=1e-4),
    "tol_1e-10":     dict(socp_tol=1e-10),
    "samples_10":    dict(samples=10),
    "samples_40":    dict(samples=40),
    "alphatol_1e-2": dict(alpha_tol=1e-2),
    "alphatol_1e-5": dict(alpha_tol=1e-5),
    "maxiter_20":    dict(socp_max_iter=20),
    "maxiter_12":    dict(socp_max_iter=12),
    "maxiter_8":     dict(socp_max_iter=8),
    # every setting written out: edit the numbers to try your own
    "tol1e-4_iter1000": dict(socp_tol=1e-4, samples=20, alpha_tol=1e-3, socp_max_iter=1000),
}
# ------------------------------------------------------------------------------------------------------
# Built from TESTS: nothing to edit below.
OPTION = dict(socp_tol="--socp-tol", samples="--samples", alpha_tol="--alpha-tol", socp_max_iter="--socp-max-iter")
NICE = dict(socp_tol="solver tolerance", samples="samples per segment", alpha_tol="α tolerance",
            socp_max_iter="max solver steps per solve")
PALETTE = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#6a4ce2", "#008a17", "#9c6b30", "#7d7d7d",
           "#4fb3d9", "#c45ab3", "#8fbc3f"]
LINESTYLES = ["--", "-.", ":", (0, (5, 2, 1, 2)), (0, (3, 1)), (0, (1, 1))]


def _settings(s):
    return {k: v for k, v in s.items() if k != "note"}


CONFIGS = {name: [] + [x for k, v in _settings(s).items() for x in (OPTION[k], f"{v:g}")] for name, s in TESTS.items()}
REF = next(iter(TESTS))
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
GOALS = ["A_south_west_room", "B_middle_room", "C_south_east_room"]
V_LIM, A_LIM, RED, TOL = 0.5, 0.2, "#d03b3b", 1.005     # broken: more than 0.5 % above the limit


def run_all():
    if not os.path.isdir(PLANS):
        sys.exit(f"{PLANS} missing: run ../run_tests.py first (it plans the house waypoints)")
    for cfg, args in CONFIGS.items():
        if ONLY and cfg not in ONLY:
            continue
        for part, cwd, cmd in (("path", PATH, ["socp_any_map.py", GRID_MAP, "--repeats", "1"]),
                               ("house", NAV2, ["socp_house.py", "--plans", PLANS, "--algorithms", *HOUSE_METHODS])):
            out = os.path.join(HERE, cfg, part)
            os.makedirs(out, exist_ok=True)
            t0 = time.perf_counter()
            with open(os.path.join(out, "command.txt"), "w") as f:      # the settings of this run, exactly
                f.write(f"config: {cfg}\nsettings: {' '.join(args) or '(the defaults at the top of the script)'}\n"
                        f"command (run in {cwd}):\n  python {' '.join(cmd + args)} --out {out}\n")
            with open(os.path.join(out, "run.log"), "w") as f:
                rc = subprocess.run([sys.executable, *cmd, *args, "--out", out], cwd=cwd, stdout=f,
                                    stderr=subprocess.STDOUT).returncode
            print(f"{cfg:<15} {part:<6} {'ok' if rc == 0 else 'FAILED, see run.log':<20} "
                  f"{time.perf_counter() - t0:6.1f} s", flush=True)


def load(cfg, part, method, goal):
    folder = os.path.join(HERE, cfg, part)
    if part == "path":
        traj, summ = (os.path.join(folder, f"grid_map_1_{method}_trajectory.csv"),
                      os.path.join(folder, "grid_map_1_summary.csv"))
    else:
        traj, summ = os.path.join(folder, method, f"{goal}_trajectory.csv"), os.path.join(folder, "summary.csv")
    if not (os.path.exists(traj) and os.path.exists(summ)):
        return None
    row = next((r for r in csv.DictReader(open(summ)) if r["method"] == NAMES[method]
                and (part == "path" or r["goal"] == goal)), None)
    if row is None:
        return None
    d = np.loadtxt(traj, delimiter=",", skiprows=1, ndmin=2)
    return dict(t=d[:, 0], pos=d[:, 1:3], speed=np.hypot(d[:, 3], d[:, 4]), acc=np.hypot(d[:, 5], d[:, 6]),
                alpha=float(row["alpha"]), ms=float(row["solve_time_ms"]), total=float(row["total_time_s"]),
                solves=row.get("solver_solves", ""), steps=row.get("solver_iterations", ""),
                peak_acc=float(row["peak_acc"]), peak_speed=float(row["peak_speed"]))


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


def deviation(d, ref):
    """Largest distance between two trajectories at the same fraction of their own total time."""
    s = np.linspace(0, 1, 3000)
    pa = np.column_stack([np.interp(s, d["t"] / d["t"][-1], d["pos"][:, k]) for k in (0, 1)])
    pb = np.column_stack([np.interp(s, ref["t"] / ref["t"][-1], ref["pos"][:, k]) for k in (0, 1)])
    return float(np.hypot(*(pa - pb).T).max())


def plot_all(cases, rows):
    fig, axes = plt.subplots(len(cases), 3, figsize=(21, 4.6 * len(cases) + 2.6),
                             gridspec_kw=dict(width_ratios=[0.8, 1, 1]), squeeze=False)
    for row_axes, (part, method, goal) in zip(axes, cases):
        ax_map, ax_v, ax_a = row_axes
        data = {c: load(c, part, method, goal) for c in CONFIGS}
        data = {c: d for c, d in data.items() if d is not None}
        ref = data.get(REF)
        if ref is None:
            for ax in row_axes:
                ax.axis("off")
            continue
        background(ax_map, part)
        info = []
        for c, d in data.items():
            kw = dict(c=COLORS[c], ls=STYLES[c], lw=1.9 if c == REF else 1.2)
            ax_map.plot(*d["pos"].T, **kw)
            ax_v.plot(d["t"], d["speed"], **kw)
            ax_a.plot(d["t"], d["acc"], **kw)
            over = (d["acc"] > TOL * A_LIM) | (d["speed"] > TOL * V_LIM)
            if over.any():                       # mark where this setting breaks a limit, on the curve it breaks
                over_v, over_a = d["speed"] > TOL * V_LIM, d["acc"] > TOL * A_LIM
                ax_map.scatter(*d["pos"][over].T, s=9, c=RED, marker="x", zorder=6, lw=.8)
                ax_v.scatter(d["t"][over_v], d["speed"][over_v], s=8, c=RED, zorder=6)
                ax_a.scatter(d["t"][over_a], d["acc"][over_a], s=8, c=RED, zorder=6)
            dev = deviation(d, ref)
            rows.append(dict(part=part, goal=goal or "grid_map_1", method=NAMES[method], config=c, alpha=d["alpha"],
                             total_time_s=d["total"], solve_time_ms=d["ms"], peak_speed=d["peak_speed"],
                             peak_acc=d["peak_acc"], acc_over_pct=round(max(0, 100 * (d["peak_acc"] / A_LIM - 1)), 2),
                             breaks_limit=bool(over.any()), max_deviation_cm=round(100 * dev, 3),
                             solves=d["solves"], solver_steps=d["steps"]))
            info.append(f"{c}: α {d['alpha']:.4f}, {d['total']:.1f} s, {d['solves']} solves/{d['steps']} steps, "
                        f"{d['ms']:,.0f} ms, "
                        f"|a| {d['peak_acc']:.4f}{' ✗' if over.any() else ''}, Δ {100 * dev:.1f} cm")
        for c in CONFIGS:                        # settings that gave no trajectory: say so in the row
            if c not in data and os.path.isdir(os.path.join(HERE, c, part)):
                info.append(f"{c}: NO TRAJECTORY (no feasible α within the step limit)")
                rows.append(dict(part=part, goal=goal or "grid_map_1", method=NAMES[method], config=c, alpha="",
                                 total_time_s="", solve_time_ms="", peak_speed="", peak_acc="", acc_over_pct="",
                                 breaks_limit="", max_deviation_cm="", solves="", solver_steps=""))
        pts = np.vstack([d["pos"] for d in data.values()])
        lo, hi = pts.min(axis=0) - .4, pts.max(axis=0) + .4
        ax_map.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), aspect="equal")
        ax_map.tick_params(labelsize=6)
        where = "path map" if part == "path" else f"house {goal.split('_')[0]}"
        ax_map.set_title(f"{where}: {NAMES[method]}", fontsize=9, loc="left")
        half = (len(info) + 1) // 2
        ax_v.set_title("\n".join(info[:half]), fontsize=5.6, loc="left")
        ax_a.set_title("\n".join(info[half:]), fontsize=5.6, loc="left")
        for ax, lim, unit in ((ax_v, V_LIM, "|v| (m/s)"), (ax_a, A_LIM, "|a| (m/s²)")):
            ax.axhline(lim, c=RED, ls="--", lw=1.2)
            ax.set_ylabel(unit, fontsize=8)
            ax.grid(color="#e1e0d9", lw=.5)
            ax.spines[["top", "right"]].set_visible(False)
            ax.tick_params(labelsize=7)
        ax_a.set_ylim(0, max(A_LIM, max(d["acc"].max() for d in data.values())) * 1.12)
    for ax in axes[-1][1:]:
        ax.set_xlabel("time (s)")
    handles = [Line2D([], [], c=COLORS[c], ls=STYLES[c], lw=2, label=LABELS[c]) for c in CONFIGS] + \
              [Line2D([], [], c=RED, ls="--", lw=1.2, label="limit (0.5 m/s, 0.2 m/s²)"),
               Line2D([], [], c=RED, ls="", marker="x", label="limit broken by more than 0.5 % (✗)")]
    fig.legend(handles=handles, loc="lower center", ncol=3, fontsize=9, frameon=False)
    fig.suptitle("SOCP settings, every case: path, speed and acceleration "
                 "(row titles: α, trajectory time, solve time, peak |a|, Δ = largest distance from the default)",
                 fontsize=12)
    fig.tight_layout(rect=(0, .04, 1, .985))
    fig.savefig(os.path.join(HERE, "all_cases.png"), dpi=100)
    plt.close(fig)


def plot_summary(rows):
    panels = [("time scale α", "alpha"), ("trajectory time (s)", "total_time_s"), ("solve time (ms)", "solve_time_ms"),
              ("peak |a| (m/s²)", "peak_acc"), ("largest distance from default (cm)", "max_deviation_cm")]
    fig, axes = plt.subplots(2, 5, figsize=(24, 8.5))
    for row_axes, (part, title) in zip(axes, [("path", "path map"), ("house", "house")]):
        for ax, (head, key) in zip(row_axes, panels):
            for i, c in enumerate(CONFIGS):
                vals = [float(r[key]) for r in rows if r["part"] == part and r["config"] == c and r[key] != ""]
                if not vals:
                    continue
                y = len(CONFIGS) - 1 - i
                ax.scatter(vals, [y] * len(vals), color=COLORS[c], s=26, zorder=3)
                ax.plot([min(vals), max(vals)], [y, y], color=COLORS[c], lw=3, alpha=.4)
            if key == "peak_acc":
                ax.axvline(A_LIM, c=RED, ls="--", lw=1.2)
            ax.set_yticks(range(len(CONFIGS)), [LABELS[c].split(":")[0] if c == REF else LABELS[c]
                                                for c in reversed(list(CONFIGS))], fontsize=7)
            ax.set_title(f"{title}: {head}", fontsize=9, loc="left")
            ax.grid(color="#e1e0d9", lw=.5)
            ax.spines[["top", "right"]].set_visible(False)
        for ax in row_axes[1:]:
            ax.tick_params(labelleft=False)
    fig.suptitle("SOCP settings: one dot per trajectory, bar = range", fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(os.path.join(HERE, "summary.png"), dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plot-only", action="store_true")
    ap.add_argument("--configs", nargs="+", help="run only these configurations (all are plotted)")
    a = ap.parse_args()
    global ONLY
    ONLY = a.configs
    if not a.plot_only:
        run_all()
    cases = [("path", m, None) for m in NAMES] + [("house", m, g) for m in HOUSE_METHODS for g in GOALS]
    rows = []
    plot_all(cases, rows)
    with open(os.path.join(HERE, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    plot_summary(rows)
    print(f"\n{'part':<6} {'config':<15} {'mean α':>8} {'mean time s':>12} {'mean solve ms':>14} "
          f"{'worst |a|':>10} {'broken':>8} {'max Δ cm':>9}")
    for part in ("path", "house"):
        for c in CONFIGS:
            rs = [r for r in rows if r["part"] == part and r["config"] == c and r["alpha"] != ""]
            missing = sum(1 for r in rows if r["part"] == part and r["config"] == c and r["alpha"] == "")
            if missing:
                print(f"{part:<6} {c:<15} no trajectory for {missing} case(s): no feasible alpha within the step limit")
            if rs:
                print(f"{part:<6} {c:<15} {np.mean([r['alpha'] for r in rs]):>8.4f} "
                      f"{np.mean([r['total_time_s'] for r in rs]):>12.2f} {np.mean([r['solve_time_ms'] for r in rs]):>14.0f} "
                      f"{max(r['peak_acc'] for r in rs):>10.4f} {sum(r['breaks_limit'] for r in rs):>5}/{len(rs):<2} "
                      f"{max(r['max_deviation_cm'] for r in rs):>9.2f}")
    print("written to", HERE)


if __name__ == "__main__":
    main()
