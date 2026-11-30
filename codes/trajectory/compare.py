"""Evaluate the minimum-snap QP against the adaptive-time SOCP on every map.

Cases
    path_figure9            the paper's Figure 9 map and A* waypoints
    path_rrt_star           the same map with RRT* waypoints (best seed of rrt_star_socp.py;
                            run that script first). Obstacles are discs here, as in RRT*.
    slam_<route>            the three Diagonal-A* routes on the house SLAM map

Both methods are judged by the SAME rules: true speed |v| and acceleration |a|
(Euclidean norm, exact maximum over the whole curve) against 0.5 m/s and 0.2 m/s^2,
and the number of samples that leave free space.

Run:     python compare.py [--alpha 1] [--allow-violation] [--timing nominal|trapezoid]
         SOCP segment times are alpha * Tbar_i with Tbar_i = d_i / 0.2 m/s (the QP's timing)
         by default, or the stop-at-every-waypoint guess with --timing trapezoid.
         --alpha fixes the SOCP time scale instead of searching for the smallest
         feasible one; output then goes to evaluation_alpha<a>/. --allow-violation: if
         that alpha is infeasible, solve without the |v|, |a| limits.
Output:  evaluation/
             summary.csv, summary.md     one row per case and method
             overview.png                all cases side by side
             <case>/paths.png            both trajectories on the map
             <case>/profiles.png         speed, |a|, ax and ay against time
"""
import argparse
import contextlib
import csv
import io
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE / "path"), str(HERE / "slam")]

import minimum_snap_paper as paper
import minimum_snap_slam as slam
import rrt_star_planner as planner
from rrt_star_plots import draw_map
from adaptive_time import peak_on_curve, solve_shortest_time
from common import (constant_speed_timing, sample_trajectory, save_figure, snap_cost_matrix,
                    solve_min_snap)

OUT_DIR = HERE / "evaluation"
RRT_WAYPOINTS = HERE / "path" / "results" / "rrt_star_socp" / "rrt_waypoints.csv"
V_MAX, A_MAX = 0.5, 0.2          # paper Table 3, used by both methods
REFERENCE_SPEED = 0.2            # QP segment timing
COLORS = {"QP": "tab:red", "SOCP": "tab:green"}
FIXED_ALPHA = None               # None: smallest feasible alpha; a number: use that alpha
SOCP_TIMING = "nominal"          # SOCP base durations: "nominal" (REFERENCE_SPEED, as the QP) or "trapezoid"
ALLOW_VIOLATION = False          # fixed alpha infeasible -> solve without the |v|, |a| limits


# --------------------------------------------------------------------------- cases
def load_cases():
    """Each case: waypoints, a function counting blocked samples, and a map drawer."""
    cases = []

    grid, waypoints = paper.load_figure9_case()

    def draw_paper(ax, grid=grid):
        ax.imshow(grid, origin="lower", extent=(0, 10, 0, 10), cmap="Greys",
                  vmin=0, vmax=1.5, interpolation="nearest")

    cases.append(dict(name="path_figure9", title="Paper Figure 9 map", waypoints=waypoints,
                      blocked=lambda pos, grid=grid: paper.samples_in_obstacles(grid, pos),
                      draw=draw_paper, qp_solver=dict(solver="OSQP", max_iter=100_000,
                                                      eps_abs=1e-8, eps_rel=1e-8)))

    if RRT_WAYPOINTS.exists():
        cases.append(dict(name="path_rrt_star", title="Figure 9 map, RRT* waypoints",
                          waypoints=np.loadtxt(RRT_WAYPOINTS, delimiter=",", skiprows=1),
                          blocked=lambda pos: np.flatnonzero(planner.inside_obstacle(pos)),
                          draw=draw_map, qp_solver=cases[0]["qp_solver"]))
    else:
        print(f"Skipping the RRT* case: run path/rrt_star_socp.py first ({RRT_WAYPOINTS} missing).")

    house, origin, res = slam.load_map()
    extent = (origin[0], origin[0] + house.shape[1] * res, origin[1], origin[1] + house.shape[0] * res)

    def draw_house(ax):
        ax.imshow(house, origin="lower", extent=extent, cmap="gray", vmin=0, vmax=255,
                  interpolation="nearest")

    for route in slam.ROUTES:
        cases.append(dict(name=f"slam_{route}", title=f"SLAM map, route {route}",
                          waypoints=slam.load_route(route),
                          blocked=lambda pos: slam.samples_not_free(house, origin, res, pos),
                          draw=draw_house, qp_solver={}))
    return cases


# --------------------------------------------------------------------------- solving
def to_normalized(coeffs, durations):
    """Rewrite real-time coefficients (t in [0, T]) for tau = t / T in [0, 1]: c_k -> c_k T^k."""
    powers = np.arange(coeffs.shape[1])
    return coeffs * (durations[:, None] ** powers)[:, :, None]


def solve_qp(case):
    durations = constant_speed_timing(case["waypoints"], REFERENCE_SPEED)
    coeffs, _ = solve_min_snap(case["waypoints"], durations, V_MAX, A_MAX, **case["qp_solver"])
    return dict(coeffs=to_normalized(coeffs, durations), durations=durations, alpha=None)


def solve_socp(case):
    with contextlib.redirect_stdout(io.StringIO()):          # keep the bisection log quiet
        alpha, coeffs, durations = solve_shortest_time(case["waypoints"], V_MAX, A_MAX, FIXED_ALPHA,
                                                        SOCP_TIMING, REFERENCE_SPEED, ALLOW_VIOLATION)
    return dict(coeffs=coeffs, durations=durations, alpha=alpha)


def evaluate(case, method, sol):
    """All numbers come from the normalized coefficients, so both methods are treated alike."""
    coeffs, durations = sol["coeffs"], sol["durations"]
    t, pos, vel, acc = sample_trajectory(coeffs, durations, points_per_segment=101, normalized=True)
    peak_v = peak_on_curve(coeffs, durations, 1)[0]
    peak_a = peak_on_curve(coeffs, durations, 2)[0]
    Q = snap_cost_matrix(1.0)
    snap = sum(np.trace(c.T @ Q @ c) / T ** 7 for c, T in zip(coeffs, durations))
    blocked = case["blocked"](pos)
    sol.update(t=t, pos=pos, vel=vel, acc=acc, blocked=blocked)
    return dict(case=case["name"], method=method,
                alpha="" if sol["alpha"] is None else round(sol["alpha"], 4),
                total_time_s=round(float(durations.sum()), 2),
                snap_cost=float(f"{snap:.4g}"),
                peak_speed=round(peak_v, 4),
                speed_over_pct=round(max(0.0, 100 * (peak_v / V_MAX - 1)), 2),
                peak_accel=round(peak_a, 4),
                accel_over_pct=round(max(0.0, 100 * (peak_a / A_MAX - 1)), 2),
                peak_abs_ax=round(float(np.abs(acc[:, 0]).max()), 4),
                peak_abs_ay=round(float(np.abs(acc[:, 1]).max()), 4),
                blocked_samples=len(blocked),
                blocked_pct=round(100 * len(blocked) / len(t), 2))


# --------------------------------------------------------------------------- figures
def alpha_note():
    a = "smallest alpha" if FIXED_ALPHA is None else f"alpha = {FIXED_ALPHA:g}"
    return f" (SOCP {a}, {SOCP_TIMING} timing)"


def plot_paths(case, sols, folder):
    fig, ax = plt.subplots(figsize=(7, 7))
    case["draw"](ax)
    wp = case["waypoints"]
    ax.plot(*wp.T, "o--", color="tab:blue", markersize=3, lw=1, label="A* waypoints")
    for method, sol in sols.items():
        ax.plot(*sol["pos"].T, color=COLORS[method], lw=2, label=method)
        if len(sol["blocked"]):
            ax.scatter(*sol["pos"][sol["blocked"]].T, color=COLORS[method], marker="x", s=30,
                       zorder=5, label=f"{method}: blocked samples")
    # Zoom to the route with a margin.
    lo, hi = wp.min(axis=0) - 0.8, wp.max(axis=0) + 0.8
    ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), aspect="equal",
           xlabel="x (m)", ylabel="y (m)", title=case["title"])
    ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    save_figure(fig, folder, "paths.png")
    plt.close(fig)


def plot_profiles(case, sols, folder):
    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(9, 10))
    for method, sol in sols.items():
        t, vel, acc, c = sol["t"], sol["vel"], sol["acc"], COLORS[method]
        axes[0].plot(t, np.linalg.norm(vel, axis=1), color=c, label=method)
        axes[1].plot(t, np.linalg.norm(acc, axis=1), color=c, label=method)
        axes[2].plot(t, acc[:, 0], color=c, label=method)
        axes[3].plot(t, acc[:, 1], color=c, label=method)
    limits = [(V_MAX, "Speed |v| (m/s)", False), (A_MAX, "|a| (m/s²)", False),
              (A_MAX, "ax (m/s²)", True), (A_MAX, "ay (m/s²)", True)]
    for ax, (limit, label, both) in zip(axes, limits):
        ax.axhline(limit, color="black", ls="--", lw=0.8, label="limit")
        if both:
            ax.axhline(-limit, color="black", ls="--", lw=0.8)
        ax.set_ylabel(label)
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right", fontsize=8)
    axes[-1].set_xlabel("Time (s)")
    fig.suptitle(f"{case['title']}: QP vs SOCP{alpha_note()}")
    fig.tight_layout()
    save_figure(fig, folder, "profiles.png")
    plt.close(fig)


def plot_overview(rows):
    cases = list(dict.fromkeys(r["case"] for r in rows))
    names = {"path_figure9": "Figure 9, A*", "path_rrt_star": "Figure 9, RRT*"}
    labels = [names.get(c, "SLAM route " + c.split("_")[1]) for c in cases]
    x, w = np.arange(len(cases)), 0.38
    panels = [("total_time_s", "Total time (s)", None),
              ("peak_speed", "Peak speed |v| (m/s)", V_MAX),
              ("peak_accel", "Peak |a| (m/s²)", A_MAX),
              ("blocked_pct", "Samples outside free space (%)", None)]
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    for ax, (key, title, limit) in zip(axes.flat, panels):
        for k, method in enumerate(COLORS):
            vals = [next(r[key] for r in rows if r["case"] == c and r["method"] == method)
                    for c in cases]
            bars = ax.bar(x + (k - 0.5) * w, vals, w, color=COLORS[method], label=method)
            ax.bar_label(bars, fmt="%.3g", fontsize=7)
        if limit:
            ax.axhline(limit, color="black", ls="--", lw=0.8, label="limit")
        ax.set_xticks(x, labels, fontsize=8)
        ax.set_title(title)
        ax.grid(axis="y", alpha=0.3)
        ax.legend(fontsize=8)
    fig.suptitle(f"Minimum-snap QP vs adaptive-time SOCP{alpha_note()}  (limits {V_MAX} m/s, {A_MAX} m/s²)")
    fig.tight_layout()
    save_figure(fig, OUT_DIR, "overview.png")
    plt.close(fig)


# --------------------------------------------------------------------------- tables
def write_tables(rows):
    keys = list(rows[0])
    with open(OUT_DIR / "summary.csv", "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)
    lines = ["| " + " | ".join(keys) + " |", "|" + "---|" * len(keys)]
    lines += ["| " + " | ".join(str(r[k]) for k in keys) + " |" for r in rows]
    (OUT_DIR / "summary.md").write_text(
        f"# QP vs SOCP{alpha_note()}\n\nLimits: speed {V_MAX} m/s, acceleration {A_MAX} m/s². "
        "Peaks are exact maxima over the whole curve.\n\n" + "\n".join(lines) + "\n")
    print("\n" + "\n".join(lines))


def main():
    global FIXED_ALPHA, OUT_DIR
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--alpha", type=float, default=None,
                    help="fixed SOCP time scale (default: smallest feasible, by bisection)")
    ap.add_argument("--timing", choices=["nominal", "trapezoid"], default="nominal")
    ap.add_argument("--allow-violation", action="store_true")
    args = ap.parse_args()
    global SOCP_TIMING, ALLOW_VIOLATION
    FIXED_ALPHA, SOCP_TIMING, ALLOW_VIOLATION = args.alpha, args.timing, args.allow_violation
    name = "evaluation" if FIXED_ALPHA is None else f"evaluation_alpha{FIXED_ALPHA:g}"
    OUT_DIR = HERE / (name + ("_trapezoid" if SOCP_TIMING == "trapezoid" else ""))
    OUT_DIR.mkdir(exist_ok=True)
    rows = []
    for case in load_cases():
        print(f"Solving {case['name']} ...")
        sols = {"QP": solve_qp(case), "SOCP": solve_socp(case)}
        rows += [evaluate(case, method, sol) for method, sol in sols.items()]
        folder = OUT_DIR / case["name"]
        plot_paths(case, sols, folder)
        plot_profiles(case, sols, folder)
    plot_overview(rows)
    write_tables(rows)


if __name__ == "__main__":
    main()
