
import argparse
import contextlib
import csv
import io
import os
import sys
import time

import matplotlib

matplotlib.use("Agg")
import cvxpy as cp
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle
from pathfinding.core.diagonal_movement import DiagonalMovement

import dwa_any_map as anymap
from replicate_5_1 import OUT_DIR, RRT_DEFAULTS, algorithms, grid_free

def trajectory_dirs(codes):
    """trajectory/ and trajectory/path/ if trajectory/ exists, else trajectory_core/ (the 5 files these
    scripts use: common, adaptive_time, rrt_star_planner, rrt_star_qp, rrt_star_plots)."""
    full = os.path.join(codes, "trajectory")
    return [full, os.path.join(full, "path")] if os.path.isdir(full) else [os.path.join(codes, "trajectory_core")]


sys.path[:0] = trajectory_dirs(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import rrt_star_qp as qp                       # noqa: E402  the paper's QP, unchanged
from adaptive_time import peak_on_curve       # noqa: E402  exact peaks along the curve
from common import constant_speed_timing, solve_min_snap   # noqa: E402

# Limits: edit these numbers to change them for every run (or override one run with --v-max/--a-max/--v-ref)
V_MAX = 0.5     # m/s,   speed limit (paper Table 3)
A_MAX = 0.2     # m/s^2, acceleration limit (paper Table 3)
V_REF = 0.2     # m/s,   reference speed: segment time T = alpha * length / V_REF (paper)
DEFAULT_LIMITS = (V_MAX, A_MAX, V_REF)
# QP solver: the best setting of settings_tests/osqp (the same trajectory, to 1 micrometre, as eps 1e-9, but in
# 100-600 OSQP steps instead of up to 400000). Edit here, or override one run with --osqp-eps / --osqp-max-iter.
OSQP_EPS = 1e-3          # OSQP accuracy (OSQP's own default, very likely the paper's)
OSQP_MAX_ITER = 4000     # OSQP step cap (OSQP's own default)
INK, MUTED, GRID, GREEN = "#0b0b0b", "#52514e", "#e1e0d9", "#1baf7a"


def clearance(occ, points):
    """Distance from each point to the nearest obstacle square or the map border (<= 0: outside free space)."""
    p = np.atleast_2d(points)
    height, width = occ.shape
    d = np.min([p[:, 0], width - p[:, 0], p[:, 1], height - p[:, 1]], axis=0)
    corners = np.column_stack(np.nonzero(occ)[::-1]).astype(float)
    if len(corners):
        dx = np.maximum(np.maximum(corners[None, :, 0] - p[:, None, 0], 0), p[:, None, 0] - corners[None, :, 0] - 1)
        dy = np.maximum(np.maximum(corners[None, :, 1] - p[:, None, 1], 0), p[:, None, 1] - corners[None, :, 1] - 1)
        d = np.minimum(d, np.hypot(dx, dy).min(axis=1))
    return d


# QP solver: OSQP first (then Clarabel if OSQP is not accurate), as rrt_star_qp.py; solver_settings.py can change it
QP_SOLVER = dict(first="osqp", osqp_eps=OSQP_EPS, osqp_max_iter=OSQP_MAX_ITER)


def solve(wp, continuity, alpha=1.0):
    """rrt_star_qp.solve_qp with every segment time scaled by alpha: T_i = alpha * d_i / V_REF.
    alpha = 1 is the paper (and gives exactly rrt_star_qp.solve_qp). Same solvers: OSQP, then
    Clarabel if OSQP is not accurate. Raises RuntimeError if the QP is infeasible at this alpha."""
    durations = alpha * constant_speed_timing(wp, V_REF)
    t0 = time.perf_counter()
    with warnings_quiet():
        accurate, used, osqp_iters = False, "OSQP", 0
        if QP_SOLVER["first"] in ("osqp", "osqp-only"):
            only = QP_SOLVER["first"] == "osqp-only"      # osqp-only: keep OSQP's result even at its step cap
            try:
                coeffs, problem = solve_min_snap(wp, durations, V_MAX, A_MAX, continuity, solver=cp.OSQP,
                                                 accept_limit=only, eps_abs=QP_SOLVER["osqp_eps"],
                                                 eps_rel=QP_SOLVER["osqp_eps"], max_iter=QP_SOLVER["osqp_max_iter"])
                accurate = problem.status == cp.OPTIMAL or only
                osqp_iters = problem.solver_stats.num_iters
            except (cp.SolverError, RuntimeError):
                if only:
                    raise RuntimeError("OSQP gave no result")
                osqp_iters = QP_SOLVER["osqp_max_iter"]
        if not accurate:
            from adaptive_time import CLARABEL_SETTINGS          # the same Clarabel settings as the SOCP
            coeffs, problem = solve_min_snap(wp, durations, V_MAX, A_MAX, continuity, solver=cp.CLARABEL,
                                             **CLARABEL_SETTINGS)
            used = "Clarabel" if QP_SOLVER["first"] == "clarabel" else "OSQP->Clarabel"
    traj = qp.Trajectory(durations, coeffs, problem.value, problem.status, time.perf_counter() - t0)
    traj.solver, traj.iterations, traj.osqp_iterations = used, problem.solver_stats.num_iters, osqp_iters
    return traj


@contextlib.contextmanager
def warnings_quiet():
    import warnings
    with warnings.catch_warnings(), contextlib.redirect_stdout(io.StringIO()):
        warnings.simplefilter("ignore")
        yield


def with_refinement(occ, wp, margin, continuity, max_rounds, alpha=1.0, solver=None, free=None):
    # solver(waypoints) -> Trajectory; default: this file's QP (socp_any_map.py passes the SOCP)
    solver = solver or (lambda w: solve(w, continuity, alpha))
    # free(points, margin): inside the map and > margin from every obstacle square (or a SLAM map's test)
    free = free or grid_free(occ)
    for rounds in range(max_rounds + 1):
        traj = solver(wp)
        _, pos, _, _, seg = traj.sample()
        bad = set(np.unique(seg[~free(pos, margin)]))
        if not bad or rounds == max_rounds:
            return wp, traj, rounds
        refined = [wp[0]]
        for j in range(len(wp) - 1):
            if j in bad:
                refined.append(0.5 * (wp[j] + wp[j + 1]))
            refined.append(wp[j + 1])
        wp = np.array(refined)


def evaluate(occ, wp, traj, rounds):
    t, pos, vel, acc, _ = traj.sample(per_seg=400)
    T = traj.durations
    normalized = traj.coeffs * (T[:, None] ** np.arange(traj.coeffs.shape[1]))[:, :, None]
    peak_v, peak_a = peak_on_curve(normalized, T, 1)[0], peak_on_curve(normalized, T, 2)[0]
    height, width = occ.shape
    i, j = np.floor(pos[:, 1]).astype(int), np.floor(pos[:, 0]).astype(int)
    on_map = (pos[:, 0] >= 0) & (pos[:, 0] < width) & (pos[:, 1] >= 0) & (pos[:, 1] < height)
    inside = np.zeros(len(pos), bool)
    inside[on_map] = occ[i[on_map], j[on_map]] == 1
    dt = np.gradient(t)
    return dict(
        waypoints=len(wp), refinement_rounds=rounds,
        total_time_s=round(float(T.sum()), 2), snap_cost=float(f"{traj.snap_cost:.4g}"),
        trajectory_length_m=round(float(np.linalg.norm(np.diff(pos, axis=0), axis=1).sum()), 3),
        peak_speed=round(float(peak_v), 4), speed_over_pct=round(max(0.0, 100 * (peak_v / V_MAX - 1)), 1),
        peak_acc=round(float(peak_a), 4), acc_over_pct=round(max(0.0, 100 * (peak_a / A_MAX - 1)), 1),
        peak_axis_acc=round(float(np.abs(acc).max()), 4),
        time_in_obstacle_s=round(float(dt[inside].sum()), 2), left_map=bool((~on_map).any()),
        min_clearance_m=round(float(clearance(occ, pos).min()), 3),
        solver_status=traj.status, solve_time_ms=round(1e3 * traj.solve_time, 1),
        solver=getattr(traj, "solver", "SOCP"), solver_iterations=getattr(traj, "iterations", ""),
        osqp_iterations=getattr(traj, "osqp_iterations", ""),
        solver_solves=getattr(traj, "solves", 1),          # SOCP: solves of the bisection on alpha
    ), (t, pos, vel, acc, inside)


def verdict(m):
    parts = []
    if m["time_in_obstacle_s"] > 0:
        parts.append(f"{m['time_in_obstacle_s']:.1f} s in obstacles")
    if m["left_map"]:
        parts.append("leaves map")
    worst = max(m["speed_over_pct"], m["acc_over_pct"])
    if worst > 1.0:                     # same 1% tolerance as batch_any_map.py
        parts.append(f"over limit: |v| +{m['speed_over_pct']:.1f}%, |a| +{m['acc_over_pct']:.1f}%")
    elif worst > 0:
        # the SOCP checks 20 points per segment; between them the true peak can be a hair higher
        parts.append(f"at the limit (+{worst:.1f}% between checked points)")
    return ", ".join(parts) or "collision-free, within limits"


def draw_map(ax, occ):
    height, width = occ.shape
    for cy, cx in zip(*np.nonzero(occ)):
        ax.add_patch(Rectangle((cx + .04, cy + .04), .92, .92, color=GREEN, alpha=.55, lw=0))
    ax.add_patch(Rectangle((0, 0), width, height, fill=False, ec=MUTED, lw=1))
    ax.set_xlim(-.2, width + .2)
    ax.set_ylim(-.2, height + .2)
    step = max(1, max(width, height) // 10)
    ax.set_xticks(range(0, width + 1, step))
    ax.set_yticks(range(0, height + 1, step))
    ax.set_aspect("equal")
    ax.grid(color=GRID, lw=.5)
    ax.set_axisbelow(True)
    ax.tick_params(labelsize=8, colors=MUTED)


def plot_overview(runs, occ, title, fname, controller="QP"):
    cols = min(3, len(runs))
    rows = -(-len(runs) // cols)
    height, width = occ.shape
    pw, ph = 5 * width / max(width, height), 5 * height / max(width, height)
    fig, axes = plt.subplots(rows, cols, figsize=(pw * cols + 1, ph * rows + 1.6), squeeze=False)
    for ax in axes.flat[len(runs):]:
        ax.axis("off")
    for ax, r in zip(axes.flat, runs):
        draw_map(ax, occ)
        _, pos, _, _, inside = r["samples"]
        ax.plot(*r["wp0"].T, "o", mfc="none", mec=INK, ms=6, label="Waypoints", zorder=4)
        added = r["wp"][~np.isin(r["wp"], r["wp0"]).all(axis=1)]
        if len(added):
            ax.plot(*added.T, "s", mfc="none", mec=MUTED, ms=5, label="Added by refinement", zorder=4)
        ax.plot(*pos.T, c=r["color"], lw=2, label=f"{controller} trajectory", zorder=3)
        if inside.any():
            ax.plot(*pos[inside].T, "x", c="#d03b3b", ms=4, label="inside obstacle", zorder=5)
        ax.plot(*r["wp0"][0], "*", c="#2a78d6", ms=15, zorder=6)
        ax.plot(*r["wp0"][-1], "*", c=INK, ms=15, zorder=6)
        m = r["m"]
        ax.set_title(f"{r['label']}: {controller} {m['total_time_s']:.1f} s\n{verdict(m)}", fontsize=10, color=INK)
        ax.legend(loc="upper left", fontsize=7, frameon=False)
    fig.suptitle(title, fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, .95), h_pad=4)
    fig.savefig(fname, dpi=150)
    plt.close(fig)


def plot_profiles(runs, title, fname, controller="QP"):
    """|v|, |a| and max(|ax|, |ay|) against time, every method; dashed red lines: the limits."""
    fig, axes = plt.subplots(3, 1, figsize=(10, 9.5), sharex=True)
    for r in runs:
        t, _, vel, acc, _ = r["samples"]
        axes[0].plot(t, np.linalg.norm(vel, axis=1), c=r["color"], lw=2, label=r["label"])
        axes[1].plot(t, np.linalg.norm(acc, axis=1), c=r["color"], lw=2, label=r["label"])
        axes[2].plot(t, np.abs(acc).max(axis=1), c=r["color"], lw=2, label=r["label"])
    rows = ((axes[0], V_MAX, "|v| (m/s)", "m/s"), (axes[1], A_MAX, "|a| (m/s²)", "m/s²"),
            (axes[2], A_MAX, "max(|ax|, |ay|) (m/s²)" + ("\nthe QP's own limit" if controller == "QP" else ""), "m/s²"))
    for ax, limit, label, unit in rows:
        ax.axhline(limit, c="#d03b3b", ls="--", lw=1.4)
        ax.annotate(f"limit {limit:g} {unit} (dashed)", (1, limit), xycoords=("axes fraction", "data"),
                    xytext=(-4, 4), textcoords="offset points", ha="right", fontsize=9, color="#d03b3b")
        ax.set_ylim(0, 1.3 * max(limit, max(l.get_ydata().max() for l in ax.get_lines() if len(l.get_ydata()) > 2)))
        ax.set_ylabel(label)
        ax.grid(color=GRID, lw=.5)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
    axes[0].legend(loc="upper left", fontsize=9, frameon=False, ncol=3)
    axes[2].set_xlabel("time (s)")
    fig.suptitle(title, fontsize=12)
    fig.tight_layout()
    fig.savefig(fname, dpi=150)
    plt.close(fig)


def plot_comparison(runs, title, fname):
    panels = [("Total time (s)", "total_time_s", "{:.1f}", None),
              ("Peak |v| (m/s)", "peak_speed", "{:.3f}", V_MAX),
              ("Peak |a| (m/s²)", "peak_acc", "{:.3f}", A_MAX),
              ("Snap cost", "snap_cost", "{:.3g}", None),
              ("Time inside obstacles (s)", "time_in_obstacle_s", "{:.2f}", None),
              ("Smallest clearance (m)", "min_clearance_m", "{:.2f}", None)]
    fig, axes = plt.subplots(2, 3, figsize=(15, 2.2 + 1.1 * len(runs)), sharey=True)
    y = np.arange(len(runs))[::-1]
    for ax, (heading, key, fmt, limit) in zip(axes.flat, panels):
        values = [r["m"][key] for r in runs]
        top = max(max(values), limit or 0) or 1
        for yi, r, v in zip(y, runs, values):
            ax.barh(yi, v, height=.62, color=r["color"], edgecolor="white", linewidth=2)
            ax.text(v + .02 * top, yi, fmt.format(v), va="center", fontsize=9, color=INK)
        if limit:
            ax.axvline(limit, c="#d03b3b", ls="--", lw=1)
        ax.set_xlim(0, 1.25 * top)
        ax.set_title(heading + ("  (dashed: limit)" if limit else ""), fontsize=10, color=INK, loc="left")
        ax.grid(axis="x", color=GRID, lw=.5)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(labelsize=8, colors=MUTED)
    for ax in axes[:, 0]:
        ax.set_yticks(y, [r["label"] for r in runs], fontsize=9, color=INK)
    fig.suptitle(title, fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(fname, dpi=150)
    plt.close(fig)


def main():
    global V_MAX, A_MAX, V_REF          # set from --v-max, --a-max, --v-ref; every function reads these
    ap = argparse.ArgumentParser(description="The paper's minimum-snap QP on any grid map, every waypoint "
                                             "method. Map files as dwa_any_map.py; cells are 1 m.")
    ap.add_argument("map", help=".txt grid or .json obstacle cells")
    ap.add_argument("--key", help="which map inside a .json holding several (e.g. paper_maps.json: 1 or 2)")
    ap.add_argument("--start", type=int, nargs=2, metavar=("X", "Y"), help="start cell")
    ap.add_argument("--goal", type=int, nargs=2, metavar=("X", "Y"), help="goal cell")
    ap.add_argument("--algorithms", nargs="+", choices=list(anymap.SEARCHES), default=list(anymap.SEARCHES),
                    help="waypoint methods to run (default: all five)")
    ap.add_argument("--diagonal", default="only_when_no_obstacle",
                    choices=["always", "only_when_no_obstacle", "if_at_most_one_obstacle"],
                    help="diagonal rule of the grid searches; the paper's own maps need 'always'")
    ap.add_argument("--p", type=float, default=0.001, help="tie-breaking coefficient of Eq. (9)")
    ap.add_argument("--repeats", type=int, default=20, help="timing repetitions per grid search")
    ap.add_argument("--rrt-seed", type=int, default=RRT_DEFAULTS["seed"])
    ap.add_argument("--rrt-iters", type=int, default=RRT_DEFAULTS["iters"])
    ap.add_argument("--rrt-margin", type=float, default=RRT_DEFAULTS["margin"])
    ap.add_argument("--max-seg", type=float, default=RRT_DEFAULTS["max_seg"])
    ap.add_argument("--continuity", type=int, choices=[2, 3], default=3,
                    help="derivatives continuous at junctions: 2 = v, a (paper text); 3 = also jerk (as the SOCP)")
    ap.add_argument("--margin", type=float, default=0.15,
                    help="refinement: split a segment whose curve comes closer than this to an obstacle (m)")
    ap.add_argument("--max-rounds", type=int, default=8, help="refinement rounds at most (0: the paper's QP only)")
    ap.add_argument("--alpha", type=float, default=1.0,
                    help="time scale: segment time = alpha * length / 0.2 m/s (1 = the paper; < 1 faster, may be infeasible)")
    ap.add_argument("--v-max", type=float, default=V_MAX, help=f"speed limit (m/s), default {V_MAX} (paper Table 3)")
    ap.add_argument("--a-max", type=float, default=A_MAX, help=f"acceleration limit (m/s^2), default {A_MAX} (paper Table 3)")
    ap.add_argument("--v-ref", type=float, default=V_REF,
                    help=f"reference speed for the segment times T = alpha * d / v_ref (m/s), default {V_REF}")
    ap.add_argument("--out", help="output folder (default results/qp_any_map/<map name>)")
    g = ap.add_argument_group("QP solver (defaults: OSQP_EPS and OSQP_MAX_ITER at the top of this file)")
    g.add_argument("--qp-solver", choices=["osqp", "osqp-only", "clarabel"], default="osqp",
                   help="osqp: OSQP (an interior-point solver only if OSQP does not reach its accuracy); "
                        "osqp-only: OSQP alone, its result kept even when it stops at --osqp-max-iter; "
                        "clarabel: the interior-point solver only")
    g.add_argument("--osqp-eps", type=float, default=OSQP_EPS, help=f"OSQP accuracy, default {OSQP_EPS}")
    g.add_argument("--osqp-max-iter", type=int, default=OSQP_MAX_ITER, help=f"OSQP step cap, default {OSQP_MAX_ITER}")
    a = ap.parse_args()
    QP_SOLVER.update(first=a.qp_solver, osqp_eps=a.osqp_eps, osqp_max_iter=a.osqp_max_iter)
    V_MAX, A_MAX, V_REF = a.v_max, a.a_max, a.v_ref

    occ, start, goal = anymap.load_map(a.map, a.key)
    height, width = occ.shape
    start = tuple(a.start or start or (0, 0))
    goal = tuple(a.goal or goal or (width - 1, height - 1))
    for label, (x, y) in (("start", start), ("goal", goal)):
        if not (0 <= x < width and 0 <= y < height) or occ[y, x]:
            raise SystemExit(f"{label} {x, y} is outside the map or an obstacle cell")

    name = os.path.splitext(os.path.basename(a.map))[0] + (f"_{a.key}" if a.key else "")
    tag = ("" if a.alpha == 1 else f"_alpha{a.alpha:g}") + \
          ("" if (V_MAX, A_MAX, V_REF) == DEFAULT_LIMITS else f"_v{V_MAX:g}_a{A_MAX:g}_vref{V_REF:g}")
    out = a.out or os.path.join(OUT_DIR, "qp_any_map", name + tag)
    os.makedirs(out, exist_ok=True)
    finders = algorithms(getattr(DiagonalMovement, a.diagonal), a.p)
    print(f"{name}: {width} x {height} cells, start {start}, goal {goal}; QP: T = {a.alpha:g} * d / {V_REF} m/s, "
          f"|vx|,|vy| <= {V_MAX}, |ax|,|ay| <= {A_MAX} at junctions, continuity {a.continuity}\n")

    runs = []
    for short in a.algorithms:
        label, color = anymap.SEARCHES[short]
        wp0, _, _, _ = anymap.plan(short, occ, start, goal, finders, a)
        if wp0 is None:
            print(f"{label}: no path, left out\n")
            continue
        try:
            wp, traj, rounds = with_refinement(occ, wp0, a.margin, a.continuity, a.max_rounds, a.alpha)
        except RuntimeError:
            print(f"{label:<22} QP infeasible at alpha = {a.alpha:g} (limits cannot be met that fast), left out")
            continue
        m, samples = evaluate(occ, wp, traj, rounds)
        runs.append(dict(short=short, label=label, color=color, wp0=wp0, wp=wp, traj=traj, m=m, samples=samples))

        base = os.path.join(out, f"{name}_{short}")
        np.savetxt(base + "_waypoints.csv", wp, delimiter=",", header="x,y", comments="", fmt="%.4f")
        t, pos, vel, acc, _ = samples
        np.savetxt(base + "_trajectory.csv", np.column_stack([t, pos, vel, acc]), delimiter=",",
                   header="t,x,y,vx,vy,ax,ay", comments="", fmt="%.10g")
        print(f"{label:<22} {m['total_time_s']:6.1f} s  peak |v| {m['peak_speed']:.3f}  peak |a| {m['peak_acc']:.3f}  "
              f"refined {rounds}x  {verdict(m)}")
    if not runs:
        raise SystemExit("no method gave a QP trajectory")

    with open(os.path.join(out, f"{name}_summary.csv"), "w", newline="") as f:
        settings = dict(map=name, width=width, height=height, start=start, goal=goal, alpha=a.alpha, v_max=V_MAX,
                        a_max=A_MAX, v_ref=V_REF, continuity=a.continuity,
                        margin=a.margin, diagonal=a.diagonal,
                        qp_solver=a.qp_solver, osqp_eps=a.osqp_eps, osqp_max_iter=a.osqp_max_iter)
        w = csv.DictWriter(f, [*settings, "method", *runs[0]["m"]])
        w.writeheader()
        w.writerows({**settings, "method": r["label"], **r["m"]} for r in runs)

    setting = f"minimum-snap QP, T = {a.alpha:g} · d / {V_REF} m/s, continuity {a.continuity}"
    plot_overview(runs, occ, f"{name} ({width} x {height} m): {setting}", os.path.join(out, f"{name}_overview.png"))
    plot_profiles(runs, f"{name}: speed and acceleration of the QP trajectories (true norms, dashed: limits)",
                  os.path.join(out, f"{name}_profiles.png"))
    plot_comparison(runs, f"{name}: QP on each method's waypoints ({setting})",
                    os.path.join(out, f"{name}_comparison.png"))
    print("\nwritten to", out)


if __name__ == "__main__":
    main()
