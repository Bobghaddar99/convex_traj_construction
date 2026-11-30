"""Extension of OTPWR (Luo et al., Machines 2024, 12, 668): RRT* waypoints + the paper's QP.

The paper finds waypoints with grid A* and smooths them with a minimum-snap QP.
Here the grid A* is replaced by RRT* in continuous space, then the SAME QP is used.

Paper setting (Fig. 9 map, 10 m x 10 m, start (0.5, 0.5), goal (8.5, 8.5))
    QP     5th-order polynomials, minimum snap, waypoints, rest at start and goal,
           continuous v and a, |v| <= 0.5 m/s and |a| <= 0.2 m/s^2 at the junctions
    times  T_j = segment length / 0.2 m/s

What is new
    1. RRT* waypoints with a safety margin, then shortcut and evenly resampled.
    2. Collision-aware refinement: when the QP curve of a segment enters an
       (inflated) obstacle, split that segment in two and solve again.
    3. Comparison with the paper's A* + QP over many random RRT* seeds.

Files
    rrt_star_planner.py   map, collision checks, paper A*, RRT*
    rrt_star_plots.py     all figures
    common.py             the minimum-snap QP

Run
    python rrt_star_qp.py               # 20 seeds, A* vs RRT*  -> path/results/rrt_star/
    python rrt_star_qp.py --rrt-only    # best RRT* run only    -> path/results/rrt_star_only/
    python rrt_star_qp.py --seeds 50 --margin 0.15 --iters 4000
"""
import argparse
import time
import warnings
from dataclasses import dataclass
from pathlib import Path

import cvxpy as cp
import numpy as np

import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # trajectory/: common.py, adaptive_time.py

import rrt_star_planner as planner
import rrt_star_plots as plots
from common import basis, constant_speed_timing, solve_min_snap

V_MAX = 0.5          # m/s
A_MAX = 0.2          # m/s^2
V_REF = 0.2          # m/s, sets the segment durations
PAPER_PDF = Path(__file__).resolve().parents[3] / "machines-12-00668-2.pdf"
RESULTS_DIR = Path(__file__).resolve().parent / "results"


# --------------------------------------------------------------------------- QP solution
@dataclass
class Trajectory:
    durations: np.ndarray       # (segments,)
    coeffs: np.ndarray          # (segments, 6, 2)
    snap_cost: float
    status: str
    solve_time: float           # seconds

    def sample(self, per_seg=200):
        """Times, positions, velocities, accelerations and the segment index of each sample."""
        times, pos, vel, acc, seg = [], [], [], [], []
        start = 0.0
        last = len(self.durations) - 1
        for j, (T, c) in enumerate(zip(self.durations, self.coeffs)):
            t = np.linspace(0, T, per_seg, endpoint=(j == last))
            times.append(start + t)
            pos.append(np.array([basis(x) for x in t]) @ c)
            vel.append(np.array([basis(x, 1) for x in t]) @ c)
            acc.append(np.array([basis(x, 2) for x in t]) @ c)
            seg.append(np.full(len(t), j))
            start += T
        return (np.concatenate(times), np.vstack(pos), np.vstack(vel), np.vstack(acc),
                np.concatenate(seg))


def solve_qp(waypoints, continuity=2):
    """The paper's minimum-snap QP. continuity = 2 (v, a; paper text) or 3 (also jerk)."""
    durations = constant_speed_timing(waypoints, V_REF)
    t0 = time.perf_counter()
    try:
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")          # an inaccurate OSQP result is re-solved below
            coeffs, problem = solve_min_snap(waypoints, durations, V_MAX, A_MAX, continuity,
                                             solver=cp.OSQP, eps_abs=1e-9, eps_rel=1e-9,
                                             max_iter=400_000)
        accurate = problem.status == cp.OPTIMAL
    except (cp.SolverError, RuntimeError):
        accurate = False
    if not accurate:
        coeffs, problem = solve_min_snap(waypoints, durations, V_MAX, A_MAX, continuity)
    return Trajectory(durations, coeffs, problem.value, problem.status, time.perf_counter() - t0)


def qp_with_refinement(waypoints, margin, continuity=2, max_rounds=8):
    return with_refinement(waypoints, margin, lambda wp: solve_qp(wp, continuity), max_rounds)


def with_refinement(waypoints, margin, solve, max_rounds=8):
    """Split every segment whose curve enters an inflated obstacle, then solve again.

    `solve(waypoints)` returns a Trajectory (QP here, SOCP in rrt_star_socp.py).
    """
    for rounds in range(max_rounds + 1):
        traj = solve(waypoints)
        _, pos, _, _, seg = traj.sample()
        bad = set(np.unique(seg[~planner.point_free(pos, margin)]))
        if not bad or rounds == max_rounds:
            return waypoints, traj, rounds
        refined = [waypoints[0]]
        for j in range(len(waypoints) - 1):
            if j in bad:
                refined.append(0.5 * (waypoints[j] + waypoints[j + 1]))
            refined.append(waypoints[j + 1])
        waypoints = np.array(refined)


def metrics(method, waypoints, traj, plan_time, rounds=0):
    t, pos, vel, acc, _ = traj.sample(per_seg=400)
    dt = np.gradient(t)
    return dict(method=method,
                waypoints=len(waypoints),
                polyline_length=float(np.linalg.norm(np.diff(waypoints, axis=0), axis=1).sum()),
                trajectory_length=float(np.linalg.norm(np.diff(pos, axis=0), axis=1).sum()),
                total_time=float(traj.durations.sum()),
                snap_cost=float(traj.snap_cost),
                time_in_obstacles=float(dt[planner.inside_obstacle(pos)].sum()),
                min_clearance=float(planner.clearance(pos).min()),
                peak_speed=float(np.hypot(vel[:, 0], vel[:, 1]).max()),
                peak_acc=float(np.abs(acc).max()),
                plan_time_ms=1e3 * plan_time,
                qp_time_ms=1e3 * traj.solve_time,
                refinement_rounds=rounds,
                status=traj.status)


# --------------------------------------------------------------------------- summaries
SUMMARY_KEYS = ["waypoints", "polyline_length", "trajectory_length", "total_time", "snap_cost",
                "time_in_obstacles", "min_clearance", "peak_speed", "peak_acc", "plan_time_ms",
                "qp_time_ms", "refinement_rounds"]


def comparison_table(astar_row, rrt_rows, best_row, args):
    lines = [f"Paper Fig. 9 map, obstacle discs r = {planner.OBS_RADIUS} m, safety margin {args.margin} m "
             f"(RRT* plans with {args.plan_margin} m), {args.iters} RRT* iterations, "
             f"{len(rrt_rows)}/{args.seeds} seeds found a path\n",
             f"{'metric':<20}{'A* + QP (paper)':>18}{'RRT* + QP mean':>18}{'RRT* std':>12}{'RRT* best':>12}"]
    for k in SUMMARY_KEYS:
        values = np.array([r[k] for r in rrt_rows], float)
        lines.append(f"{k:<20}{astar_row[k]:>18.4g}{values.mean():>18.4g}"
                     f"{values.std():>12.3g}{best_row[k]:>12.4g}")
    return "\n".join(lines)


def rrt_only_summary(best_row, traj, n_runs, continuity):
    _, _, vel, acc, _ = traj.sample(per_seg=400)
    b = best_row
    return "\n".join([
        f"RRT* + minimum-snap QP on the paper's Fig. 9 map "
        f"(continuity up to {'jerk' if continuity == 3 else 'acceleration'}), "
        f"best of {n_runs} seeds (seed {b['seed']})",
        f"  waypoints {b['waypoints']}, path length {b['polyline_length']:.3f} m, "
        f"trajectory length {b['trajectory_length']:.3f} m, travel time {b['total_time']:.2f} s",
        f"  snap cost J {b['snap_cost']:.4e}, QP status {b['status']}, "
        f"QP solve time {b['qp_time_ms']:.1f} ms",
        f"  peak |vx| {np.abs(vel[:, 0]).max():.3f}, peak |vy| {np.abs(vel[:, 1]).max():.3f} m/s "
        f"(limit {V_MAX})",
        f"  peak |ax| {np.abs(acc[:, 0]).max():.3f}, peak |ay| {np.abs(acc[:, 1]).max():.3f} m/s^2 "
        f"(limit {A_MAX})",
        f"  time inside obstacles {b['time_in_obstacles']:.2f} s, "
        f"minimum clearance {b['min_clearance']:.3f} m",
    ])


def write_summary(out, text):
    print("\n" + text)
    (out / "summary.txt").write_text(text + "\n")
    print(f"\nFigures and summary written to {out}")


# --------------------------------------------------------------------------- main
def parse_args():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--iters", type=int, default=4000)
    ap.add_argument("--margin", type=float, default=0.15, help="safety margin around obstacles (m)")
    ap.add_argument("--obs-radius", type=float, default=0.25, help="obstacle disc radius (m)")
    ap.add_argument("--plan-margin", type=float, default=0.3,
                    help="margin used by RRT* and the shortcut (m)")
    ap.add_argument("--max-seg", type=float, default=1.5,
                    help="max waypoint spacing after the shortcut (m)")
    ap.add_argument("--cont", type=int, default=2, choices=[2, 3],
                    help="continuity at junctions: 2 = v and a (paper text), 3 = also jerk")
    ap.add_argument("--paper-pdf", type=Path, default=PAPER_PDF,
                    help="paper PDF, used to cut out Fig. 10 for the comparison figure")
    ap.add_argument("--rrt-only", action="store_true",
                    help="only RRT* + QP figures (trajectory, velocity, acceleration)")
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()
    if args.out is None:
        args.out = RESULTS_DIR / ("rrt_star_only" if args.rrt_only else "rrt_star")
    return args


def main():
    args = parse_args()
    planner.set_obstacle_radius(args.obs_radius)
    args.out.mkdir(parents=True, exist_ok=True)

    # The paper's method: grid A* + QP.
    a_wp, a_time, a_expanded = planner.astar_paper()
    a_traj = solve_qp(a_wp, args.cont)
    a_row = metrics("A* + QP", a_wp, a_traj, a_time)
    print(f"A* (paper): {len(a_wp)} waypoints, {a_expanded} expanded cells, "
          f"path {a_row['polyline_length']:.4f} m")

    # The extension: RRT* + QP, one run per seed. Keep the best run.
    rrt_rows, best = [], None
    rank_by = "snap_cost" if args.rrt_only else "polyline_length"
    for seed in range(args.seeds):
        raw, nodes, parent, plan_time = planner.rrt_star(np.random.default_rng(seed),
                                                         args.plan_margin, args.iters)
        if raw is None:
            print(f"seed {seed:2d}: no path found")
            continue
        wp0 = planner.resample(planner.shortcut(raw, args.plan_margin), args.max_seg)
        wp, traj, rounds = qp_with_refinement(wp0, args.margin, args.cont)
        row = metrics("RRT* + QP", wp, traj, plan_time, rounds)
        row["seed"] = seed
        rrt_rows.append(row)
        print(f"seed {seed:2d}: path {row['polyline_length']:.3f} m, {row['waypoints']} wp, "
              f"T {row['total_time']:.1f} s, J {row['snap_cost']:.3e}, "
              f"in-obstacle {row['time_in_obstacles']:.2f} s, "
              f"clearance {row['min_clearance']:.3f} m, refine {rounds}")
        if best is None or row[rank_by] < best["row"][rank_by]:
            best = dict(row=row, raw=raw, wp=wp, traj=traj, nodes=nodes, parent=parent)

    if best is None:
        print("RRT* found no path for any seed; try a smaller --margin or more --iters.")
        return

    if args.rrt_only:
        plots.plot_rrt_only(args.out, best["wp"], best["traj"], best["row"], V_MAX, A_MAX)
        write_summary(args.out, rrt_only_summary(best["row"], best["traj"], len(rrt_rows), args.cont))
        return

    plots.plot_comparison(args.out, a_wp, a_traj, best, [a_row] + rrt_rows, V_MAX)
    plots.plot_acceleration(args.out, a_traj, best["traj"], A_MAX)
    plots.plot_velocity_acceleration(args.out, a_traj, best["traj"], V_MAX, A_MAX)

    # Our A* + QP next to the paper's Fig. 10, with and without jerk continuity.
    other = 3 if args.cont == 2 else 2
    name = {2: "acceleration", 3: "jerk"}
    versions = [(f"Ours: A* + QP, continuous up to {name[args.cont]}", a_traj),
                (f"Ours: A* + QP, continuous up to {name[other]}", solve_qp(a_wp, other))]
    plots.plot_paper_comparison(args.out, args.paper_pdf, versions)
    for label, traj in versions:
        plots.print_fig10_comparison(traj, label)

    write_summary(args.out, comparison_table(a_row, rrt_rows, best["row"], args))


if __name__ == "__main__":
    main()
