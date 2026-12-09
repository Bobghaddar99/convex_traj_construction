"""The adaptive-time SOCP on any grid map, for every waypoint method.

Same maps, waypoints, refinement, checks and figures as qp_any_map.py; only the smoother differs.

SOCP (trajectory/adaptive_time.solve_shortest_time, used unchanged)
    5th-order polynomial per segment, minimum snap, through every waypoint, rest at start and goal,
    v, a and jerk continuous at the junctions,
    TRUE limits ||v|| <= V_MAX and ||a|| <= A_MAX (Euclidean norm = second-order cones),
    checked at 20 points along EVERY segment, not only at the junctions,
    segment time T_i = alpha * d_i / V_REF, with alpha found by bisection: the smallest alpha
    whose SOCP is feasible, i.e. the shortest total time that keeps the limits
    (--alpha fixes it instead; an infeasible fixed alpha is reported and left out)
Refinement as in qp_any_map.py: a segment whose curve comes closer than --margin to an obstacle
square gets a waypoint at its midpoint and the SOCP is solved again.

Run:
    python socp_any_map.py results/grid_map_1.txt
    python socp_any_map.py maps_violating/map_10x10_density30_seed75.txt --algorithms diagonal
    python socp_any_map.py results/grid_map_1.txt --alpha 1        # same timing as the paper's QP

Output, in results/socp_any_map/<map name>/ (or --out): the same files as qp_any_map.py.
"""
import argparse
import contextlib
import csv
import io
import os
import time

import numpy as np
from pathfinding.core.diagonal_movement import DiagonalMovement

import dwa_any_map as anymap
import qp_any_map as qpm
from replicate_5_1 import OUT_DIR, RRT_DEFAULTS, algorithms
from adaptive_time import solve_shortest_time     # trajectory/, on the path through qp_any_map
from common import snap_cost_matrix

# Limits: edit these numbers to change them for every run (or override one run with --v-max/--a-max/--v-ref)
V_MAX = 0.5     # m/s,   speed limit (paper Table 3), the same as the QP's
A_MAX = 0.2     # m/s^2, acceleration limit (paper Table 3)
V_REF = 0.2     # m/s,   reference speed: segment time T = alpha * length / V_REF (same timing as the QP)
DEFAULT_LIMITS = (V_MAX, A_MAX, V_REF)
# SOCP solver: the best setting of settings_tests/socp (within the limits in every case, the fastest that is;
# 10 samples breaks the limits, 40 samples costs 2-3x the time). Edit here, or override one run with
# --clarabel-tol / --samples / --alpha-tol / --clarabel-max-iter.
SOCP_TOL = 1e-8          # solver accuracy
SAMPLES = 20             # points per segment where ||v|| and ||a|| are constrained
ALPHA_TOL = 1e-3         # the bisection on alpha stops when its bracket is narrower than this
SOCP_MAX_ITER = 200      # solver steps per SOCP solve (8 or fewer makes alpha, and the time, larger)


def set_solver(tol=SOCP_TOL, samples=SAMPLES, alpha_tol=ALPHA_TOL, max_iter=SOCP_MAX_ITER):
    """Put the SOCP solver settings into adaptive_time (the SOCP and its bisection on alpha read them there).
    The whole set is passed on every solve: cvxpy keeps solver settings between solves of one problem."""
    import adaptive_time as at
    at.CLARABEL_SETTINGS.clear()
    at.CLARABEL_SETTINGS.update(tol_gap_abs=tol, tol_gap_rel=tol, tol_feas=tol, max_iter=max_iter)
    at.ALPHA_TOL = alpha_tol
    at.SAMPLES_PER_SEGMENT = samples


def solve(wp, alpha=None, timing="nominal"):
    """The SOCP through the waypoints, as a real-time Trajectory like the QP's.
    alpha None: smallest feasible alpha (bisection). Raises RuntimeError if no alpha works."""
    t0 = time.perf_counter()
    import adaptive_time as at
    solves0, steps0 = at.STATS["solves"], at.STATS["steps"]
    try:
        with contextlib.redirect_stdout(io.StringIO()):            # keep the bisection log quiet
            alpha, coeffs, durations = solve_shortest_time(wp, V_MAX, A_MAX, alpha, timing, V_REF)
    except SystemExit as e:                                         # fixed alpha infeasible
        raise RuntimeError(str(e)) from None
    # normalized time tau in [0, 1] -> local time t in [0, T]: c_k -> c_k / T^k
    powers = np.arange(coeffs.shape[1])
    real = coeffs / (durations[:, None] ** powers)[:, :, None]
    Q = snap_cost_matrix(1.0)
    snap = sum(np.trace(c.T @ Q @ c) / T ** 7 for c, T in zip(coeffs, durations))
    traj = qpm.qp.Trajectory(durations, real, snap, "optimal", time.perf_counter() - t0)
    traj.alpha = alpha
    traj.solver = "SOCP"
    traj.solves = at.STATS["solves"] - solves0                     # SOCP solves of the bisection
    traj.iterations = at.STATS["steps"] - steps0                   # solver steps over all of them
    return traj


def main():
    global V_MAX, A_MAX, V_REF          # set from --v-max, --a-max, --v-ref; every function reads these
    ap = argparse.ArgumentParser(description="The adaptive-time SOCP on any grid map, every waypoint method. "
                                             "Map files as dwa_any_map.py; cells are 1 m.")
    ap.add_argument("map", help=".txt grid or .json obstacle cells")
    ap.add_argument("--key", help="which map inside a .json holding several (e.g. paper_maps.json: 1 or 2)")
    ap.add_argument("--start", type=int, nargs=2, metavar=("X", "Y"), help="start cell")
    ap.add_argument("--goal", type=int, nargs=2, metavar=("X", "Y"), help="goal cell")
    ap.add_argument("--algorithms", nargs="+", choices=list(anymap.SEARCHES), default=list(anymap.SEARCHES),
                    help="waypoint methods to run (default: all five)")
    ap.add_argument("--diagonal", default="only_when_no_obstacle",
                    choices=["always", "only_when_no_obstacle", "if_at_most_one_obstacle"])
    ap.add_argument("--p", type=float, default=0.001, help="tie-breaking coefficient of Eq. (9)")
    ap.add_argument("--repeats", type=int, default=20, help="timing repetitions per grid search")
    ap.add_argument("--rrt-seed", type=int, default=RRT_DEFAULTS["seed"])
    ap.add_argument("--rrt-iters", type=int, default=RRT_DEFAULTS["iters"])
    ap.add_argument("--rrt-margin", type=float, default=RRT_DEFAULTS["margin"])
    ap.add_argument("--max-seg", type=float, default=RRT_DEFAULTS["max_seg"])
    ap.add_argument("--alpha", type=float, default=None,
                    help="fix the time scale (default: the smallest feasible alpha, found by bisection)")
    ap.add_argument("--timing", choices=["nominal", "trapezoid"], default="nominal",
                    help="base segment times: nominal = d / V_REF (as the QP), trapezoid = stop at every waypoint")
    ap.add_argument("--margin", type=float, default=0.15,
                    help="refinement: split a segment whose curve comes closer than this to an obstacle (m)")
    ap.add_argument("--max-rounds", type=int, default=8, help="refinement rounds at most (0: no refinement)")
    ap.add_argument("--v-max", type=float, default=V_MAX, help=f"speed limit (m/s), default {V_MAX}")
    ap.add_argument("--a-max", type=float, default=A_MAX, help=f"acceleration limit (m/s^2), default {A_MAX}")
    ap.add_argument("--v-ref", type=float, default=V_REF, help=f"reference speed for the base times (m/s), default {V_REF}")
    ap.add_argument("--out", help="output folder (default results/socp_any_map/<map name>)")
    g = ap.add_argument_group("SOCP solver (defaults: SOCP_TOL, SAMPLES, ALPHA_TOL, SOCP_MAX_ITER at the top of this file)")
    g.add_argument("--socp-tol", "--clarabel-tol", dest="socp_tol", type=float, default=SOCP_TOL,
                   help=f"solver accuracy, default {SOCP_TOL}")
    g.add_argument("--samples", type=int, default=SAMPLES,
                   help=f"points per segment where ||v|| and ||a|| are constrained, default {SAMPLES}")
    g.add_argument("--alpha-tol", type=float, default=ALPHA_TOL,
                   help=f"the bisection on alpha stops when its bracket is narrower than this, default {ALPHA_TOL}")
    g.add_argument("--socp-max-iter", "--clarabel-max-iter", dest="socp_max_iter", type=int, default=SOCP_MAX_ITER,
                   help=f"solver steps per SOCP solve, default {SOCP_MAX_ITER}")
    a = ap.parse_args()
    set_solver(a.socp_tol, a.samples, a.alpha_tol, a.socp_max_iter)
    V_MAX, A_MAX, V_REF = a.v_max, a.a_max, a.v_ref
    qpm.V_MAX, qpm.A_MAX, qpm.V_REF = V_MAX, A_MAX, V_REF      # the checks and figures of qp_any_map use these

    occ, start, goal = anymap.load_map(a.map, a.key)
    height, width = occ.shape
    start = tuple(a.start or start or (0, 0))
    goal = tuple(a.goal or goal or (width - 1, height - 1))
    for label, (x, y) in (("start", start), ("goal", goal)):
        if not (0 <= x < width and 0 <= y < height) or occ[y, x]:
            raise SystemExit(f"{label} {x, y} is outside the map or an obstacle cell")

    name = os.path.splitext(os.path.basename(a.map))[0] + (f"_{a.key}" if a.key else "")
    tag = ("" if a.alpha is None else f"_alpha{a.alpha:g}") + ("" if a.timing == "nominal" else "_trapezoid") + \
          ("" if (V_MAX, A_MAX, V_REF) == DEFAULT_LIMITS else f"_v{V_MAX:g}_a{A_MAX:g}_vref{V_REF:g}")
    out = a.out or os.path.join(OUT_DIR, "socp_any_map", name + tag)
    os.makedirs(out, exist_ok=True)
    finders = algorithms(getattr(DiagonalMovement, a.diagonal), a.p)
    alpha_text = "smallest feasible alpha" if a.alpha is None else f"alpha {a.alpha:g}"
    print(f"{name}: {width} x {height} cells, start {start}, goal {goal}; SOCP: ||v|| <= {V_MAX}, ||a|| <= {A_MAX} "
          f"along every segment, T = alpha * d / {V_REF} m/s ({a.timing}), {alpha_text}\n")

    runs = []
    for short in a.algorithms:
        label, color = anymap.SEARCHES[short]
        wp0, _, _, _ = anymap.plan(short, occ, start, goal, finders, a)
        if wp0 is None:
            print(f"{label}: no path, left out\n")
            continue
        try:
            wp, traj, rounds = qpm.with_refinement(occ, wp0, a.margin, None, a.max_rounds,
                                                   solver=lambda w: solve(w, a.alpha, a.timing))
        except RuntimeError as e:
            print(f"{label:<22} SOCP infeasible ({e}), left out")
            continue
        m, samples = qpm.evaluate(occ, wp, traj, rounds)
        m = {"alpha": round(float(traj.alpha), 4), **m}
        runs.append(dict(short=short, label=label, color=color, wp0=wp0, wp=wp, traj=traj, m=m, samples=samples))

        base = os.path.join(out, f"{name}_{short}")
        np.savetxt(base + "_waypoints.csv", wp, delimiter=",", header="x,y", comments="", fmt="%.4f")
        t, pos, vel, acc, _ = samples
        np.savetxt(base + "_trajectory.csv", np.column_stack([t, pos, vel, acc]), delimiter=",",
                   header="t,x,y,vx,vy,ax,ay", comments="", fmt="%.10g")
        print(f"{label:<22} alpha {traj.alpha:.4f}  {m['total_time_s']:6.1f} s  peak |v| {m['peak_speed']:.3f}  "
              f"peak |a| {m['peak_acc']:.3f}  refined {rounds}x  {qpm.verdict(m)}")
    if not runs:
        raise SystemExit("no method gave an SOCP trajectory")

    with open(os.path.join(out, f"{name}_summary.csv"), "w", newline="") as f:
        settings = dict(map=name, width=width, height=height, start=start, goal=goal, v_max=V_MAX, a_max=A_MAX,
                        v_ref=V_REF, timing=a.timing, fixed_alpha=a.alpha, margin=a.margin, diagonal=a.diagonal,
                        socp_tol=a.socp_tol, samples=a.samples, alpha_tol=a.alpha_tol, socp_max_iter=a.socp_max_iter)
        w = csv.DictWriter(f, [*settings, "method", *runs[0]["m"]])
        w.writeheader()
        w.writerows({**settings, "method": r["label"], **r["m"]} for r in runs)

    setting = f"adaptive-time SOCP, ||v|| <= {V_MAX:g}, ||a|| <= {A_MAX:g}, {alpha_text}"
    qpm.plot_overview(runs, occ, f"{name} ({width} x {height} m): {setting}",
                      os.path.join(out, f"{name}_overview.png"), controller="SOCP")
    qpm.plot_profiles(runs, f"{name}: speed and acceleration of the SOCP trajectories (true norms, dashed: limits)",
                      os.path.join(out, f"{name}_profiles.png"), controller="SOCP")
    qpm.plot_comparison(runs, f"{name}: SOCP on each method's waypoints ({setting})",
                        os.path.join(out, f"{name}_comparison.png"))
    print("\nwritten to", out)


if __name__ == "__main__":
    main()
