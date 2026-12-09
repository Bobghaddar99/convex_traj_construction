"""One figure per case: for each solver-settings test, the path, the speed and the time to solve,
for the QP and the SOCP. Reads only the results of run_tests.py.

Rows:    path map QP, path map SOCP, house QP, house SOCP (one planner and goal, --method / --goal)
Columns: path on the map | |v| against time (limit dashed) | solve time of that trajectory per test
         (SOCP: all its solves of the bisection on alpha), and the trajectory time in the label

Run (after run_tests.py):
    python plot_overview.py                                  # Diagonal A*, house goal B
    python plot_overview.py --method rrt --goal C_south_east_room
Output here: overview_<method>_<goal>.png
"""
import argparse
import csv
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D

import plot_trajectories as pt          # tests, colours, styles, trajectory loading, map backgrounds

HERE = pt.HERE
NAMES = {"dijkstra": "Dijkstra (Reference)", "euclidean": "Euclidean Distance", "manhattan": "Manhattan Distance",
         "diagonal": "Diagonal Distance", "rrt": "RRT*"}
SETTINGS = {"1_default": "defaults", "2_qp_clarabel": "--qp-solver clarabel",
            "3_socp_strict": "--samples 40 --alpha-tol 1e-4",
            "4_loose_fast": "--clarabel-tol 1e-5 --osqp-eps 1e-5 --samples 10"}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--method", default="diagonal", choices=list(NAMES))
    ap.add_argument("--goal", default="B_middle_room", help="house goal")
    a = ap.parse_args()

    summary = list(csv.DictReader(open(os.path.join(HERE, "summary.csv"))))

    def solve_ms(test, part):
        goal = "grid_map_1" if part.startswith("path") else a.goal
        r = next((r for r in summary if r["test"] == test and r["part"] == part and r["goal"] == goal
                  and r["method"] == NAMES[a.method]), None)
        return None if r is None else float(r["solve_time_ms"])

    rows = [("path_qp", "Path map (grid_map_1): QP"), ("path_socp", "Path map (grid_map_1): SOCP"),
            ("house_qp", f"House ({a.goal.split('_')[0]}): QP"), ("house_socp", f"House ({a.goal.split('_')[0]}): SOCP")]
    fig, axes = plt.subplots(len(rows), 3, figsize=(18, 3.6 * len(rows) + 1.4),
                             gridspec_kw=dict(width_ratios=[1, 1.5, 1]))
    for (part, title), (ax_map, ax_v, ax_t) in zip(rows, axes):
        goal = "grid_map_1" if part.startswith("path") else a.goal
        trs = {t: pt.trajectory(t, part, a.method, goal) for t in pt.TESTS}
        trs = {t: v for t, v in trs.items() if v is not None}
        if not trs:
            for ax in (ax_map, ax_v, ax_t):
                ax.axis("off")
            continue
        pt.draw_background(ax_map, part)
        for t, tr in trs.items():
            kw = dict(c=pt.COLORS[t], ls=pt.STYLES[t], lw=1.7)
            ax_map.plot(*tr["pos"].T, **kw)
            ax_v.plot(tr["t"], tr["speed"], **kw)
        pts = np.vstack([tr["pos"] for tr in trs.values()])
        lo, hi = pts.min(axis=0) - .6, pts.max(axis=0) + .6
        ax_map.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), aspect="equal")
        ax_map.set_title(f"{title}, {NAMES[a.method]}: path", fontsize=9, loc="left")
        ax_map.tick_params(labelsize=7)

        base = trs.get("1_default")
        diffs = {t: (0.0 if base is None or t == "1_default" else pt.max_difference(base, tr)) for t, tr in trs.items()}
        ax_v.axhline(pt.V_LIM, c=pt.RED, ls="--", lw=1.2)
        ax_v.set_title("speed |v|: trajectory time  " + "  ".join(
            f"{t.split('_', 1)[0]}: {tr['t'][-1]:.1f} s" for t, tr in trs.items())
            + "   |   largest path difference from 1: " + ", ".join(
            f"{t.split('_', 1)[0]}: {100 * d:.1f} cm" for t, d in diffs.items() if t != "1_default"), fontsize=7.5, loc="left")
        ax_v.set_ylabel("|v| (m/s)", fontsize=8)

        times = [(t, solve_ms(t, part)) for t in trs]
        y = np.arange(len(times))[::-1]
        top = max(v for _, v in times if v is not None) or 1
        for yi, (t, v) in zip(y, times):
            if v is None:
                continue
            ax_t.barh(yi, v, height=.62, color=pt.COLORS[t], edgecolor="white")
            ax_t.text(v + .02 * top, yi, f"{v:,.0f} ms", va="center", fontsize=8)
        ax_t.set_yticks(y, [t for t, _ in times], fontsize=8)
        ax_t.set_xlim(0, 1.3 * top)
        ax_t.set_title("time to solve this trajectory" + (" (all bisection solves)" if part.endswith("socp") else ""),
                       fontsize=9, loc="left")
        for ax in (ax_v, ax_t):
            ax.grid(color="#e1e0d9", lw=.5)
            ax.set_axisbelow(True)
            ax.spines[["top", "right"]].set_visible(False)
            ax.tick_params(labelsize=7)
    axes[-1][1].set_xlabel("time (s)")
    axes[-1][2].set_xlabel("milliseconds")
    handles = [Line2D([], [], c=pt.COLORS[t], ls=pt.STYLES[t], lw=2, label=f"{t}: {SETTINGS[t]}") for t in pt.TESTS] + \
              [Line2D([], [], c=pt.RED, ls="--", lw=1.2, label="speed limit 0.5 m/s")]
    fig.legend(handles=handles, loc="lower center", ncol=3, frameon=False, fontsize=8.5)
    fig.suptitle(f"Solver settings: path, speed and time to solve, QP and SOCP ({NAMES[a.method]})", fontsize=12)
    fig.tight_layout(rect=(0, .05, 1, .97))
    out = os.path.join(HERE, f"overview_{a.method}_{a.goal if a.goal else ''}.png")
    fig.savefig(out, dpi=120)
    plt.close(fig)
    print("written", out)


if __name__ == "__main__":
    main()
