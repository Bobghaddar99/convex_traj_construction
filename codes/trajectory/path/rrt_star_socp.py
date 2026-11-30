"""RRT* waypoints + the adaptive-time SOCP, compared with the QP on the paper's Figure 9 map.

For every random seed the same RRT* waypoints are smoothed twice:
    QP     the paper's minimum-snap QP (segment time = length / 0.2 m/s, limits per axis
           at the junctions only)
    SOCP   the adaptive-time SOCP (true |v| and |a| limits along every segment, shortest time)
Both use the collision-aware refinement of rrt_star_qp.py (split a segment whose curve
enters an inflated obstacle, then solve again) and keep jerk continuous.
The paper's A* waypoints are solved the same two ways as a reference.

All methods are judged by the same rules: exact peak |v| and |a| over the whole curve
against 0.5 m/s and 0.2 m/s^2, time inside obstacles and minimum clearance.

Run:     python rrt_star_socp.py [--seeds 20] [--alpha 1] [--allow-violation] [--timing nominal|trapezoid]
         SOCP segment times T_i = alpha * Tbar_i, Tbar_i = d_i / 0.2 m/s (the QP's timing) by
         default, or the stop-at-every-waypoint guess with --timing trapezoid.
         --alpha fixes alpha instead of searching for the smallest feasible one; output then
         goes to rrt_star_socp_alpha<a>/. --allow-violation: an infeasible fixed alpha is
         solved without the |v|, |a| limits.
Output:  path/results/rrt_star_socp/
             summary.csv, summary.txt   A* and RRT* (mean, std, best seed) for QP and SOCP
             per_seed.csv               every RRT* seed
             trajectories.png           A* and best RRT* seed, QP vs SOCP on the map
             profiles.png               |v| and |a| against time for the four combinations
             seed_statistics.png        spread over the seeds
             rrt_waypoints.csv          best seed's RRT* waypoints (used by compare.py)
"""
import argparse
import contextlib
import csv
import io
import sys
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # trajectory/: common.py, adaptive_time.py

import rrt_star_planner as planner
from adaptive_time import peak_on_curve, solve_shortest_time
from common import snap_cost_matrix
from rrt_star_plots import draw_map
from rrt_star_qp import A_MAX, V_MAX, Trajectory, metrics, solve_qp, with_refinement

OUT_DIR = Path(__file__).resolve().parent / "results" / "rrt_star_socp"
COLORS = {"QP": "tab:red", "SOCP": "tab:green"}


# --------------------------------------------------------------------------- solvers
FIXED_ALPHA = None   # None: smallest feasible alpha (bisection); a number: use that alpha
TIMING = "nominal"   # SOCP base durations: "nominal" (d / 0.2 m/s, as the QP) or "trapezoid"
ALLOW_VIOLATION = False


def solve_socp(waypoints):
    """Adaptive-time SOCP, returned as a real-time Trajectory like the QP's."""
    t0 = time.perf_counter()
    with contextlib.redirect_stdout(io.StringIO()):          # keep the bisection log quiet
        alpha, coeffs, durations = solve_shortest_time(waypoints, V_MAX, A_MAX, FIXED_ALPHA, TIMING,
                                                        allow_violation=ALLOW_VIOLATION)
    # tau = t / T in [0, 1]  ->  local time t in [0, T]:  c_k -> c_k / T^k
    powers = np.arange(coeffs.shape[1])
    real = coeffs / (durations[:, None] ** powers)[:, :, None]
    Q = snap_cost_matrix(1.0)
    snap = sum(np.trace(c.T @ Q @ c) / T ** 7 for c, T in zip(coeffs, durations))
    traj = Trajectory(durations, real, snap, "optimal", time.perf_counter() - t0)
    traj.alpha = alpha
    return traj


SOLVERS = {"QP": lambda wp: solve_qp(wp, continuity=3), "SOCP": solve_socp}


def evaluate(method, waypoints, traj, plan_time, rounds):
    """rrt_star_qp.metrics plus the exact peaks of |v| and |a|."""
    row = metrics(method, waypoints, traj, plan_time, rounds)
    T = traj.durations
    normalized = traj.coeffs * (T[:, None] ** np.arange(traj.coeffs.shape[1]))[:, :, None]
    row["peak_speed"] = peak_on_curve(normalized, T, 1)[0]
    row["peak_acc"] = peak_on_curve(normalized, T, 2)[0]
    row["speed_over_pct"] = max(0.0, 100 * (row["peak_speed"] / V_MAX - 1))
    row["acc_over_pct"] = max(0.0, 100 * (row["peak_acc"] / A_MAX - 1))
    return row


# --------------------------------------------------------------------------- tables
KEYS = ["waypoints", "polyline_length", "total_time", "snap_cost", "peak_speed", "speed_over_pct",
        "peak_acc", "acc_over_pct", "time_in_obstacles", "min_clearance", "refinement_rounds"]


def summary_rows(astar, rrt, best_seed):
    rows = []
    for method in SOLVERS:
        rows.append(dict(planner="A*", method=method, stat="value",
                         **{k: astar[method][k] for k in KEYS}))
        runs = [r for r in rrt if r["method"] == method]
        values = {k: np.array([r[k] for r in runs], float) for k in KEYS}
        best = next(r for r in runs if r["seed"] == best_seed)
        rows.append(dict(planner="RRT*", method=method, stat="mean", **{k: v.mean() for k, v in values.items()}))
        rows.append(dict(planner="RRT*", method=method, stat="std", **{k: v.std() for k, v in values.items()}))
        rows.append(dict(planner="RRT*", method=method, stat=f"best (seed {best_seed})",
                         **{k: best[k] for k in KEYS}))
    return rows


def write_csv(path, rows):
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def write_text_table(path, rows, header):
    cols = ["planner", "method", "stat"] + KEYS
    widths = [8, 6, 15] + [max(10, len(k) + 1) for k in KEYS]
    lines = [header, "", "".join(f"{c:>{w}}" for c, w in zip(cols, widths))]
    for r in rows:
        cells = [r["planner"], r["method"], r["stat"]] + [f"{r[k]:.4g}" for k in KEYS]
        lines.append("".join(f"{c:>{w}}" for c, w in zip(cells, widths)))
    text = "\n".join(lines)
    path.write_text(text + "\n")
    print("\n" + text)


# --------------------------------------------------------------------------- figures
def plot_trajectories(astar, best, out):
    fig, axes = plt.subplots(1, 2, figsize=(13, 6.5))
    for ax, (title, results) in zip(axes, (("Paper A* waypoints", astar),
                                           (f"RRT* waypoints (seed {best['seed']})", best))):
        draw_map(ax)
        for method, color in COLORS.items():
            wp, traj, row = results["wp"][method], results["traj"][method], results[method]
            _, pos, _, _, _ = traj.sample(per_seg=200)
            hit = planner.inside_obstacle(pos)
            ax.plot(*pos.T, c=color, lw=2.2,
                    label=f"{method}: {row['total_time']:.1f} s, peak |a| {row['peak_acc']:.3f}")
            ax.scatter(*wp[1:-1].T, s=22, facecolors="none", edgecolors=color, zorder=5)
            if hit.any():
                ax.scatter(*pos[hit].T, s=8, c="k", zorder=6)
        ax.scatter([], [], s=8, c="k", label="inside an obstacle")
        ax.set_title(title)
        ax.legend(loc="lower right", fontsize=8)
    fig.suptitle("QP vs SOCP on the paper's Figure 9 map"
                 + (f" (SOCP smallest alpha, {TIMING} timing)" if FIXED_ALPHA is None
                    else f" (SOCP alpha = {FIXED_ALPHA:g}, {TIMING} timing)"))
    fig.tight_layout()
    fig.savefig(out / "trajectories.png", dpi=150)
    plt.close(fig)


def plot_profiles(astar, best, out):
    fig, axes = plt.subplots(2, 2, figsize=(13, 7), sharey="row")
    for col, (title, results) in enumerate((("A*", astar), (f"RRT* seed {best['seed']}", best))):
        for method, color in COLORS.items():
            t, _, vel, acc, _ = results["traj"][method].sample(per_seg=200)
            axes[0, col].plot(t, np.hypot(*vel.T), c=color, label=method)
            axes[1, col].plot(t, np.hypot(*acc.T), c=color, label=method)
        for row, (limit, label) in enumerate(((V_MAX, "|v| (m/s)"), (A_MAX, "|a| (m/s²)"))):
            ax = axes[row, col]
            ax.axhline(limit, color="black", ls="--", lw=0.8, label="limit")
            ax.set_ylabel(label)
            ax.grid(alpha=0.3)
            ax.legend(fontsize=8, loc="upper right")
        axes[0, col].set_title(title)
        axes[1, col].set_xlabel("time (s)")
    fig.suptitle("Speed and acceleration: QP vs SOCP")
    fig.tight_layout()
    fig.savefig(out / "profiles.png", dpi=150)
    plt.close(fig)


def plot_seed_statistics(astar, rrt, out):
    panels = [("total_time", "total time (s)", None), ("peak_acc", "peak |a| (m/s²)", A_MAX),
              ("peak_speed", "peak |v| (m/s)", V_MAX), ("min_clearance", "min clearance (m)", None)]
    jitter = np.random.default_rng(0)
    fig, axes = plt.subplots(1, 4, figsize=(15, 3.8))
    for ax, (key, label, limit) in zip(axes, panels):
        for k, (method, color) in enumerate(COLORS.items()):
            values = [r[key] for r in rrt if r["method"] == method]
            ax.boxplot(values, positions=[k], widths=0.5)
            ax.scatter(k + jitter.uniform(-0.1, 0.1, len(values)), values, s=10, c=color, alpha=0.7)
            ax.scatter(k, astar[method][key], marker="*", s=150, c=color, edgecolors="k", zorder=5)
        if limit:
            ax.axhline(limit, color="black", ls="--", lw=0.8)
        ax.set_xticks(range(len(COLORS)), list(COLORS))
        ax.set_title(label, fontsize=10)
        ax.grid(axis="y", alpha=0.3)
    fig.suptitle(f"RRT* over {len(rrt) // 2} seeds (dots) and paper A* (stars); dashed: limit",
                 fontsize=10)
    fig.tight_layout()
    fig.savefig(out / "seed_statistics.png", dpi=150)
    plt.close(fig)


# --------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--iters", type=int, default=4000)
    ap.add_argument("--margin", type=float, default=0.15, help="safety margin around obstacles (m)")
    ap.add_argument("--plan-margin", type=float, default=0.3, help="margin used by RRT* (m)")
    ap.add_argument("--max-seg", type=float, default=1.5, help="max waypoint spacing (m)")
    ap.add_argument("--alpha", type=float, default=None,
                    help="fixed SOCP time scale (default: smallest feasible, by bisection)")
    ap.add_argument("--timing", choices=["nominal", "trapezoid"], default="nominal")
    ap.add_argument("--allow-violation", action="store_true")
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()
    global FIXED_ALPHA, TIMING, ALLOW_VIOLATION
    FIXED_ALPHA, TIMING, ALLOW_VIOLATION = args.alpha, args.timing, args.allow_violation
    if args.out is None:
        name = "rrt_star_socp" if args.alpha is None else f"rrt_star_socp_alpha{args.alpha:g}"
        args.out = OUT_DIR.with_name(name + ("_trapezoid" if args.timing == "trapezoid" else ""))
    args.out.mkdir(parents=True, exist_ok=True)

    # Reference: the paper's A* waypoints, both methods.
    a_wp, a_time, _ = planner.astar_paper()
    astar = dict(wp={}, traj={})
    for method, solve in SOLVERS.items():
        wp, traj, rounds = with_refinement(a_wp, args.margin, solve)
        astar["wp"][method], astar["traj"][method] = wp, traj
        astar[method] = evaluate(method, wp, traj, a_time, rounds)
        print(f"A*   {method:4s}: T {astar[method]['total_time']:6.1f} s, "
              f"peak |a| {astar[method]['peak_acc']:.3f}, refine {rounds}")

    # RRT*: the same waypoints for both methods in every seed.
    rrt, runs = [], {}
    for seed in range(args.seeds):
        raw, _, _, plan_time = planner.rrt_star(np.random.default_rng(seed), args.plan_margin, args.iters)
        if raw is None:
            print(f"seed {seed:2d}: no path found")
            continue
        wp0 = planner.resample(planner.shortcut(raw, args.plan_margin), args.max_seg)
        run = dict(seed=seed, wp0=wp0, wp={}, traj={})
        for method, solve in SOLVERS.items():
            wp, traj, rounds = with_refinement(wp0, args.margin, solve)
            row = evaluate(method, wp, traj, plan_time, rounds)
            row["seed"] = seed
            rrt.append(row)
            run["wp"][method], run["traj"][method], run[method] = wp, traj, row
        runs[seed] = run
        print(f"seed {seed:2d}: QP T {run['QP']['total_time']:5.1f} s |a| {run['QP']['peak_acc']:.3f}   "
              f"SOCP T {run['SOCP']['total_time']:5.1f} s |a| {run['SOCP']['peak_acc']:.3f}   "
              f"in-obstacle QP/SOCP {run['QP']['time_in_obstacles']:.2f}/{run['SOCP']['time_in_obstacles']:.2f} s")

    # Best seed: fastest collision-free SOCP trajectory.
    safe = [s for s, r in runs.items() if r["SOCP"]["time_in_obstacles"] == 0] or list(runs)
    best = runs[min(safe, key=lambda s: runs[s]["SOCP"]["total_time"])]

    np.savetxt(args.out / "rrt_waypoints.csv", best["wp0"], delimiter=",", header="x,y",
               comments="", fmt="%.6f")
    write_csv(args.out / "per_seed.csv", rrt)
    rows = summary_rows(astar, rrt, best["seed"])
    write_csv(args.out / "summary.csv", rows)
    write_text_table(args.out / "summary.txt", rows,
                     f"Figure 9 map, obstacle discs r = {planner.OBS_RADIUS} m, margin {args.margin} m, "
                     f"{len(runs)}/{args.seeds} RRT* seeds found a path. "
                     f"Limits {V_MAX} m/s, {A_MAX} m/s^2. SOCP alpha: "
                     f"{'smallest feasible' if args.alpha is None else f'fixed at {args.alpha:g}'}, {args.timing} timing.")
    plot_trajectories(astar, best, args.out)
    plot_profiles(astar, best, args.out)
    plot_seed_statistics(astar, rrt, args.out)
    print(f"\nResults written to {args.out}")


if __name__ == "__main__":
    main()
