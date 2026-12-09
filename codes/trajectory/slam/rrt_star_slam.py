"""RRT* on the TurtleBot3 house SLAM map, smoothed by the SOCP (and the QP for reference).

Same start (0, 0) and the same three goals as the Diagonal-A* routes (nav2/goals.json).
Free space = known free pixels of the SLAM map (> 240); unknown and occupied are blocked.

Planning   RRT* keeps PLAN_MARGIN = 0.3 m from anything not free (as Diagonal-A*: 0.12 m
           robot radius + margin), then greedy shortcut and resampling (segments <= --max-seg).
Smoothing  QP    minimum snap, T_i = d_i / 0.2 m/s, per-axis limits at the junctions only
           SOCP  minimum snap, T_i = alpha * d_i / 0.2 m/s, true |v|, |a| limits along every
                 segment, smallest feasible alpha
           Both: a segment whose curve comes closer than --margin to a non-free pixel is
           split at its midpoint and the problem solved again (as rrt_star_qp.py).
Judged     exact peak |v|, |a| against 0.5 m/s, 0.2 m/s^2; samples outside known free space;
           minimum clearance to a non-free pixel.

Run:     python rrt_star_slam.py [--seeds 10] [--route B_middle_room]
Output:  slam/results/rrt_star_slam/
             summary.txt, summary.csv    per route: Diagonal-A* + QP/SOCP, RRT* mean/std/best
             per_seed.csv
             <route>_comparison.png      best seed: map, |v|, |a| (Diagonal-A* SOCP for reference)
"""
import argparse
import contextlib
import csv
import io
import json
import sys
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import ndimage

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parent / "path"), str(HERE)]

import minimum_snap_slam as slam
import rrt_star_planner as planner
from adaptive_time import peak_on_curve, solve_shortest_time
from common import constant_speed_timing, sample_trajectory, snap_cost_matrix, solve_min_snap

OUT_DIR = HERE / "results" / "rrt_star_slam"
GOALS = slam.HOUSE / "nav2" / "goals.json"
START = np.array([0.0, 0.0])
V_MAX, A_MAX, NOMINAL_SPEED = 0.5, 0.2, 0.2
PLAN_MARGIN = 0.3
COLORS = {"QP": "tab:red", "SOCP": "tab:green"}

# --------------------------------------------------------------------------- map
GRID, ORIGIN, RES = slam.load_map()
FREE = GRID > slam.FREE_PIXEL
CLEAR = ndimage.distance_transform_edt(FREE) * RES          # distance to nearest non-free pixel
BOUNDS = (ORIGIN, ORIGIN + np.array(GRID.shape[::-1]) * RES)


def clearance(points):
    """Distance to the nearest non-free pixel (0 outside free space or off the map)."""
    points = np.atleast_2d(points)
    cols, rows = np.floor((points - ORIGIN) / RES).astype(int).T
    inside = (rows >= 0) & (rows < GRID.shape[0]) & (cols >= 0) & (cols < GRID.shape[1])
    out = np.zeros(len(points))
    out[inside] = CLEAR[rows[inside], cols[inside]]
    return out


def free(points, margin):
    return clearance(points) > margin


# --------------------------------------------------------------------------- solvers
def solve_qp(wp):
    T = constant_speed_timing(wp, NOMINAL_SPEED)
    c, _ = solve_min_snap(wp, T, V_MAX, A_MAX)
    powers = np.arange(c.shape[1])
    return dict(coeffs=c * (T[:, None] ** powers)[:, :, None], durations=T, alpha=None)


def solve_socp(wp):
    with contextlib.redirect_stdout(io.StringIO()):
        alpha, c, T = solve_shortest_time(wp, V_MAX, A_MAX, None, "nominal", NOMINAL_SPEED)
    return dict(coeffs=c, durations=T, alpha=alpha)


SOLVERS = {"QP": solve_qp, "SOCP": solve_socp}


def with_refinement(wp, margin, solve, max_rounds=8):
    for rounds in range(max_rounds + 1):
        t0 = time.perf_counter()
        sol = solve(wp)
        sol["solve_time"] = time.perf_counter() - t0
        t, pos, _, _ = sample_trajectory(sol["coeffs"], sol["durations"], points_per_segment=101,
                                         normalized=True)
        seg = np.minimum((np.searchsorted(np.cumsum(sol["durations"]), t, side="left")),
                         len(sol["durations"]) - 1)
        bad = set(np.unique(seg[~free(pos, margin)]))
        if not bad or rounds == max_rounds:
            return wp, sol, rounds
        refined = [wp[0]]
        for j in range(len(wp) - 1):
            if j in bad:
                refined.append(0.5 * (wp[j] + wp[j + 1]))
            refined.append(wp[j + 1])
        wp = np.array(refined)


def evaluate(method, wp, sol, rounds):
    c, T = sol["coeffs"], sol["durations"]
    t, pos, vel, acc = sample_trajectory(c, T, points_per_segment=101, normalized=True)
    sol.update(t=t, pos=pos, vel=vel, acc=acc)
    pv, pa = peak_on_curve(c, T, 1)[0], peak_on_curve(c, T, 2)[0]
    Q = snap_cost_matrix(1.0)
    blocked = slam.samples_not_free(GRID, ORIGIN, RES, pos)
    sol["blocked"] = blocked
    return dict(method=method, alpha="" if sol["alpha"] is None else round(sol["alpha"], 4),
                waypoints=len(wp),
                polyline_length=float(np.linalg.norm(np.diff(wp, axis=0), axis=1).sum()),
                total_time=float(T.sum()),
                snap_cost=float(sum(np.trace(ci.T @ Q @ ci) / Ti ** 7 for ci, Ti in zip(c, T))),
                peak_speed=pv, speed_over_pct=max(0.0, 100 * (pv / V_MAX - 1)),
                peak_acc=pa, acc_over_pct=max(0.0, 100 * (pa / A_MAX - 1)),
                blocked_pct=100 * len(blocked) / len(t),
                min_clearance=float(clearance(pos).min()),
                refinement_rounds=rounds)


# --------------------------------------------------------------------------- output
KEYS = ["waypoints", "polyline_length", "total_time", "snap_cost", "peak_speed", "speed_over_pct",
        "peak_acc", "acc_over_pct", "blocked_pct", "min_clearance", "refinement_rounds"]


def plot_route(route, astar, best, out):
    fig = plt.figure(figsize=(15, 6.5))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.4])
    ax_map = fig.add_subplot(gs[:, 0])
    ax_v, ax_a = fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, 1])
    extent = (BOUNDS[0][0], BOUNDS[1][0], BOUNDS[0][1], BOUNDS[1][1])
    ax_map.imshow(GRID, origin="lower", extent=extent, cmap="gray", vmin=0, vmax=255,
                  interpolation="nearest")
    ax_map.plot(*astar["wp0"].T, ":", color="tab:blue", lw=1.2, label="Diagonal-A* waypoints")
    ax_map.plot(*best["wp0"].T, "o--", color="k", ms=3, lw=0.8, label=f"RRT* waypoints (seed {best['seed']})")
    lines = [("RRT* + QP", best, "QP", "tab:red", "-"), ("RRT* + SOCP", best, "SOCP", "tab:green", "-"),
             ("Diag-A* + SOCP", astar, "SOCP", "tab:blue", "--")]
    for label, res, m, color, ls in lines:
        sol, row = res["sol"][m], res[m]
        ax_map.plot(*sol["pos"].T, color=color, lw=1.8, ls=ls, label=f"{label}: {row['total_time']:.1f} s")
        if len(sol["blocked"]):
            ax_map.scatter(*sol["pos"][sol["blocked"]].T, color=color, marker="x", s=20, zorder=5)
        ax_v.plot(sol["t"], np.linalg.norm(sol["vel"], axis=1), color=color, ls=ls,
                  label=f"{label} (peak {row['peak_speed']:.3f})")
        ax_a.plot(sol["t"], np.linalg.norm(sol["acc"], axis=1), color=color, ls=ls,
                  label=f"{label} (peak {row['peak_acc']:.3f})")
    pts = np.vstack([astar["wp0"], best["wp0"]])
    lo, hi = pts.min(axis=0) - 0.6, pts.max(axis=0) + 0.6
    ax_map.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), aspect="equal", xlabel="x (m)",
               ylabel="y (m)", title="Trajectories")
    ax_map.legend(loc="best", fontsize=7)
    for ax, lim, lab in ((ax_v, V_MAX, "|v| (m/s)"), (ax_a, A_MAX, "|a| (m/s²)")):
        ax.axhline(lim, color="black", ls="--", lw=0.8, label="limit")
        ax.set_ylabel(lab)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7, loc="upper right")
    ax_a.set_xlabel("time (s)")
    fig.suptitle(f"SLAM map, route {route}: RRT* + QP vs RRT* + SOCP (smallest alpha, nominal timing)")
    fig.tight_layout()
    fig.savefig(out / f"{route}_comparison.png", dpi=150)
    plt.close(fig)


def write_csv(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)


# --------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--iters", type=int, default=6000)
    ap.add_argument("--route", choices=slam.ROUTES, action="append")
    ap.add_argument("--margin", type=float, default=0.15,
                    help="refine a segment whose curve comes closer than this to a non-free pixel (m)")
    ap.add_argument("--max-seg", type=float, default=1.0, help="max waypoint spacing after resampling (m)")
    args = ap.parse_args()
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    goals = json.load(open(GOALS))["test"]

    per_seed, summary = [], []
    for route in args.route or slam.ROUTES:
        goal = np.array([goals[route]["x"], goals[route]["y"]])

        astar = dict(wp0=slam.load_route(route), sol={})
        for m, solve in SOLVERS.items():
            wp, sol, rounds = with_refinement(astar["wp0"], args.margin, solve)
            astar["sol"][m], astar[m] = sol, evaluate(m, wp, sol, rounds)
        print(f"{route}  Diag-A*: QP {astar['QP']['total_time']:.1f} s |a| {astar['QP']['peak_acc']:.3f}   "
              f"SOCP {astar['SOCP']['total_time']:.1f} s |a| {astar['SOCP']['peak_acc']:.3f}")

        runs = []
        for seed in range(args.seeds):
            raw, _, _, plan_time = planner.rrt_star(np.random.default_rng(seed), PLAN_MARGIN, args.iters,
                                                    start=START, goal=goal, bounds=BOUNDS, free=free)
            if raw is None:
                print(f"  seed {seed:2d}: no path found")
                continue
            wp0 = planner.resample(planner.shortcut(raw, PLAN_MARGIN, free=free), args.max_seg)
            run = dict(seed=seed, wp0=wp0, sol={}, plan_time=plan_time)
            for m, solve in SOLVERS.items():
                wp, sol, rounds = with_refinement(wp0, args.margin, solve)
                run["sol"][m] = sol
                run[m] = evaluate(m, wp, sol, rounds)
                per_seed.append(dict(route=route, seed=seed, plan_time_s=plan_time, **run[m]))
            runs.append(run)
            print(f"  seed {seed:2d}: {len(wp0):2d} wp, {run['SOCP']['polyline_length']:.2f} m   "
                  f"QP {run['QP']['total_time']:5.1f} s |a| {run['QP']['peak_acc']:.3f}   "
                  f"SOCP {run['SOCP']['total_time']:5.1f} s |a| {run['SOCP']['peak_acc']:.3f} "
                  f"(alpha {run['SOCP']['alpha']})   blocked QP/SOCP "
                  f"{run['QP']['blocked_pct']:.1f}/{run['SOCP']['blocked_pct']:.1f} %")
        if not runs:
            continue

        safe = [r for r in runs if r["SOCP"]["blocked_pct"] == 0] or runs
        best = min(safe, key=lambda r: r["SOCP"]["total_time"])
        np.savetxt(OUT_DIR / f"{route}_rrt_waypoints.csv", best["wp0"], delimiter=",",
                   header="x,y", comments="", fmt="%.4f")
        for m in SOLVERS:
            summary.append(dict(route=route, planner="Diag-A*", method=m, stat="value",
                                **{k: astar[m][k] for k in KEYS}))
        for m in SOLVERS:
            vals = {k: np.array([r[m][k] for r in runs], float) for k in KEYS}
            summary.append(dict(route=route, planner="RRT*", method=m, stat="mean",
                                **{k: v.mean() for k, v in vals.items()}))
            summary.append(dict(route=route, planner="RRT*", method=m, stat="std",
                                **{k: v.std() for k, v in vals.items()}))
            summary.append(dict(route=route, planner="RRT*", method=m, stat=f"best (seed {best['seed']})",
                                **{k: best[m][k] for k in KEYS}))
        plot_route(route, astar, best, OUT_DIR)

    write_csv(OUT_DIR / "per_seed.csv", per_seed)
    write_csv(OUT_DIR / "summary.csv", summary)
    cols = ["route", "planner", "method", "stat"] + KEYS
    widths = [18, 8, 6, 15] + [max(10, len(k) + 1) for k in KEYS]
    lines = [f"TurtleBot3 house SLAM map. RRT* margin {PLAN_MARGIN} m, {args.seeds} seeds, "
             f"{args.iters} iterations. SOCP: smallest alpha, nominal timing {NOMINAL_SPEED} m/s. "
             f"Limits {V_MAX} m/s, {A_MAX} m/s^2.", "",
             "".join(f"{c:>{w}}" for c, w in zip(cols, widths))]
    for r in summary:
        cells = [r["route"][:17], r["planner"], r["method"], r["stat"]] + [f"{r[k]:.4g}" for k in KEYS]
        lines.append("".join(f"{c:>{w}}" for c, w in zip(cells, widths)))
    text = "\n".join(lines)
    (OUT_DIR / "summary.txt").write_text(text + "\n")
    print("\n" + text + f"\n\nResults written to {OUT_DIR}")


if __name__ == "__main__":
    main()
