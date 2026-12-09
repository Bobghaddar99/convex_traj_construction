"""The paper's minimum-snap QP on the house SLAM map, for every goal and waypoint method of plan_house.py.

The QP is qp_any_map.solve(), unchanged (the same one as for the random maps):
    5th-order polynomial per segment, minimum snap, through every waypoint, rest at start and goal,
    v, a (and jerk with --continuity 3) continuous at the junctions,
    |vx|, |vy| <= V_MAX and |ax|, |ay| <= A_MAX at the junctions only (the paper),
    segment time T_i = alpha * d_i / V_REF (alpha = 1: the paper)
What is house-specific: the waypoints come from plan_house.py (nav2/plans/<map>/<method>/<goal>.csv), and
collisions are checked on the SLAM map itself: a sample is blocked when its pixel is not known free (> 240),
clearance is the distance to the nearest such pixel. Refinement as in trajectory/slam/rrt_star_slam.py: a
segment whose curve comes closer than --margin (0.15 m) to a non-free pixel gets a waypoint at its midpoint.

Run (first: python plan_house.py):
    python qp_house.py
    python qp_house.py --alpha 0.8
    python qp_house.py --map ../runs/my_map/map_005.yaml        # waypoints from plans/map_005/
Output, in nav2/qp_house/<map name>[_settings]/ (or --out):
    paths.png        one panel per goal: every method's QP curve on the map (red x: samples in non-free space)
    profiles.png     |v|, |a| and max(|ax|, |ay|) against time, one row per goal, limits dashed
    comparison.png   one bar chart per measure, bars grouped by goal
    summary.csv      one row per goal and method
    <method>/<goal>_waypoints.csv, <method>/<goal>_trajectory.csv (t, x, y, vx, vy, ax, ay)
"""
import argparse
import csv
import glob
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from scipy import ndimage

import plan_house as ph                            # map loading, method names and colours (sets the paths)
import qp_any_map as qpm                           # the QP and its helpers, unchanged
from adaptive_time import peak_on_curve            # exact peaks along the curve

# Limits: edit these numbers to change them for every run (or override one run with --v-max/--a-max/--v-ref)
V_MAX = 0.5     # m/s,   speed limit (paper Table 3)
A_MAX = 0.2     # m/s^2, acceleration limit (paper Table 3)
V_REF = 0.2     # m/s,   reference speed: segment time T = alpha * length / V_REF (paper)
DEFAULT_LIMITS = (V_MAX, A_MAX, V_REF)
# QP solver: the best setting of settings_tests/osqp (the same trajectory, to 1 micrometre, as eps 1e-9, but in
# 100-600 OSQP steps instead of up to 400000). Edit here, or override one run with --osqp-eps / --osqp-max-iter.
OSQP_EPS = 1e-3          # OSQP accuracy (OSQP's own default, very likely the paper's)
OSQP_MAX_ITER = 4000     # OSQP step cap (OSQP's own default)
INK, MUTED, GRID, RED = "#0b0b0b", "#52514e", "#e1e0d9", "#d03b3b"


class HouseMap:
    """The SLAM map: known free pixels, distance to the nearest non-free pixel."""

    def __init__(self, yaml_path):
        self.image, self.res, (self.ox, self.oy) = ph.load_map(yaml_path)
        free_px = np.flipud(self.image) > ph.FREE_PIXEL
        self.dist = ndimage.distance_transform_edt(free_px) * self.res
        self.extent = [self.ox, self.ox + self.image.shape[1] * self.res,
                       self.oy, self.oy + self.image.shape[0] * self.res]

    def clearance(self, points):
        p = np.atleast_2d(points)
        cols, rows = np.floor((p - (self.ox, self.oy)) / self.res).astype(int).T
        inside = (rows >= 0) & (rows < self.dist.shape[0]) & (cols >= 0) & (cols < self.dist.shape[1])
        out = np.zeros(len(p))
        out[inside] = self.dist[rows[inside], cols[inside]]
        return out

    def free(self, points, margin):
        return self.clearance(points) > margin


def evaluate(house, wp, traj, rounds):
    """The same measures as qp_any_map.evaluate, with the SLAM map as the obstacle test."""
    t, pos, vel, acc, _ = traj.sample(per_seg=400)
    T = traj.durations
    normalized = traj.coeffs * (T[:, None] ** np.arange(traj.coeffs.shape[1]))[:, :, None]
    peak_v, peak_a = peak_on_curve(normalized, T, 1)[0], peak_on_curve(normalized, T, 2)[0]
    clear = house.clearance(pos)
    blocked = clear <= 0                       # pixel not known free (wall, furniture, unknown)
    dt = np.gradient(t)
    return dict(
        waypoints=len(wp), refinement_rounds=rounds,
        total_time_s=round(float(T.sum()), 2), snap_cost=float(f"{traj.snap_cost:.4g}"),
        trajectory_length_m=round(float(np.linalg.norm(np.diff(pos, axis=0), axis=1).sum()), 3),
        peak_speed=round(float(peak_v), 4), speed_over_pct=round(max(0.0, 100 * (peak_v / qpm.V_MAX - 1)), 1),
        peak_acc=round(float(peak_a), 4), acc_over_pct=round(max(0.0, 100 * (peak_a / qpm.A_MAX - 1)), 1),
        peak_axis_acc=round(float(np.abs(acc).max()), 4),
        time_in_obstacle_s=round(float(dt[blocked].sum()), 2), left_map=False,
        min_clearance_m=round(float(clear.min()), 3),
        solver_status=traj.status, solve_time_ms=round(1e3 * traj.solve_time, 1),
        solver=getattr(traj, "solver", "SOCP"), solver_iterations=getattr(traj, "iterations", ""),
        osqp_iterations=getattr(traj, "osqp_iterations", ""),
        solver_solves=getattr(traj, "solves", 1),          # SOCP: solves of the bisection on alpha
    ), (t, pos, vel, acc, blocked)


def plot_paths(house, runs, goals, controller, title, fname):
    fig, axes = plt.subplots(1, len(goals), figsize=(6.5 * len(goals), 6.4), squeeze=False)
    for ax, goal in zip(axes[0], goals):
        ax.imshow(house.image, cmap="gray", vmin=0, vmax=255, extent=house.extent, interpolation="nearest")
        rs = [r for r in runs if r["goal"] == goal]
        for r in rs:
            _, pos, _, _, blocked = r["samples"]
            ax.plot(*pos.T, c=r["color"], lw=1.8, label=f"{r['label']}: {r['m']['total_time_s']:.1f} s")
            if blocked.any():
                ax.plot(*pos[blocked].T, "x", c=RED, ms=4, zorder=5)
            ax.plot(*r["wp"].T, "o", ms=2.5, mfc="none", mec=r["color"], mew=0.8)
        if rs:
            pts = np.vstack([r["samples"][1] for r in rs])
            lo, hi = pts.min(axis=0) - 1, pts.max(axis=0) + 1
            ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]))
            ax.plot(*rs[0]["wp"][0], "*", c="#2a78d6", ms=16, mec="k", zorder=6)
            ax.plot(*rs[0]["wp"][-1], "*", c="k", ms=16, zorder=6)
        ax.set_aspect("equal")
        ax.set_title(goal.replace("_", " "), fontsize=11)
        ax.set_xlabel("map x (m)")
        ax.legend(loc="best", fontsize=7, framealpha=0.85, title=f"{controller} (red x: in non-free space)",
                  title_fontsize=7)
    axes[0][0].set_ylabel("map y (m)")
    fig.suptitle(title, fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, .94))
    fig.savefig(fname, dpi=130)
    plt.close(fig)


def plot_profiles(runs, goals, controller, title, fname):
    fig, axes = plt.subplots(len(goals), 3, figsize=(17, 2.9 * len(goals) + 1.2), squeeze=False)
    for row, goal in zip(axes, goals):
        for r in (r for r in runs if r["goal"] == goal):
            t, _, vel, acc, _ = r["samples"]
            row[0].plot(t, np.linalg.norm(vel, axis=1), c=r["color"], lw=1.5)
            row[1].plot(t, np.linalg.norm(acc, axis=1), c=r["color"], lw=1.5)
            row[2].plot(t, np.abs(acc).max(axis=1), c=r["color"], lw=1.5)
        for ax, limit, unit in ((row[0], qpm.V_MAX, "|v| (m/s)"), (row[1], qpm.A_MAX, "|a| (m/s²)"),
                                (row[2], qpm.A_MAX, "max(|ax|,|ay|)")):
            ax.axhline(limit, c=RED, ls="--", lw=1.4)
            ax.annotate(f"limit {limit:g}", (1, limit), xycoords=("axes fraction", "data"), xytext=(-4, 4),
                        textcoords="offset points", ha="right", fontsize=8, color=RED)
            ax.set_ylabel(f"{goal.split('_')[0]}: {unit}", fontsize=8)
            ax.grid(color=GRID, lw=.5)
            ax.set_axisbelow(True)
            ax.spines[["top", "right"]].set_visible(False)
            ax.tick_params(labelsize=8, colors=MUTED)
    for ax, head in zip(axes[0], ["Speed", "Acceleration (vector norm)",
                                  "Largest |ax| or |ay|" + (" (the QP's own limit)" if controller == "QP" else "")]):
        ax.set_title(head, fontsize=10)
    for ax in axes[-1]:
        ax.set_xlabel("time (s)")
    seen = list(dict.fromkeys((r["label"], r["color"]) for r in runs))
    handles = [Line2D([], [], color=c, lw=2, label=l) for l, c in seen] + \
              [Line2D([], [], color=RED, ls="--", lw=1.4, label="limit")]
    fig.legend(handles=handles, loc="lower center", ncol=len(handles), frameon=False, fontsize=9)
    fig.suptitle(title, fontsize=12)
    fig.tight_layout(rect=(0, .05, 1, .95))
    fig.savefig(fname, dpi=130)
    plt.close(fig)


def plot_comparison(runs, goals, title, fname):
    panels = [("Total time (s)", "total_time_s", "{:.1f}", None), ("Peak |v| (m/s)", "peak_speed", "{:.3f}", qpm.V_MAX),
              ("Peak |a| (m/s²)", "peak_acc", "{:.3f}", qpm.A_MAX), ("Snap cost", "snap_cost", "{:.3g}", None),
              ("Time in non-free space (s)", "time_in_obstacle_s", "{:.2f}", None),
              ("Smallest clearance (m)", "min_clearance_m", "{:.2f}", None)]
    labels = list(dict.fromkeys(r["label"] for r in runs))
    group = len(labels) + 1
    fig, axes = plt.subplots(2, 3, figsize=(16, 2 + 0.36 * group * len(goals) * 2), sharey=True)
    for ax, (heading, key, fmt, limit) in zip(axes.flat, panels):
        values = [r["m"][key] for r in runs]
        top = max(values + [limit or 0]) or 1
        for gi, goal in enumerate(goals):
            for li, lab in enumerate(labels):
                r = next((r for r in runs if r["goal"] == goal and r["label"] == lab), None)
                if r is None:
                    continue
                y = -(gi * group + li)
                ax.barh(y, r["m"][key], height=0.8, color=r["color"], edgecolor="white", linewidth=1.2)
                ax.text(r["m"][key] + .02 * top, y, fmt.format(r["m"][key]), va="center", fontsize=7, color=INK)
        if limit:
            ax.axvline(limit, c=RED, ls="--", lw=1.2)
        ax.set_xlim(0, 1.3 * top)
        ax.set_title(heading + ("   (red dashed: limit)" if limit else ""), fontsize=10, color=INK, loc="left")
        ax.grid(axis="x", color=GRID, lw=.5)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(labelsize=8, colors=MUTED)
    for ax in axes[:, 0]:
        ax.set_yticks([-(gi * group + (len(labels) - 1) / 2) for gi in range(len(goals))],
                      [g.replace("_", " ") for g in goals], fontsize=9)
    colors = dict((r["label"], r["color"]) for r in runs)
    fig.legend(handles=[Line2D([], [], color=colors[l], lw=7, label=l) for l in labels], loc="lower center",
               ncol=len(labels), frameon=False, fontsize=9)
    fig.suptitle(title, fontsize=12)
    fig.tight_layout(rect=(0, .05, 1, .95))
    fig.savefig(fname, dpi=130)
    plt.close(fig)


def run_house(controller, solver_for, defaults, extra_args=None, out_root="qp_house", tag_extra="",
              solver_defaults=None):
    """Shared by qp_house.py and socp_house.py: parse options, smooth every saved waypoint set, save."""
    v0, a0, r0 = defaults
    ap = argparse.ArgumentParser(description=__doc__ if controller == "QP" else None,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", default=os.path.join(ph.ROOT, "maps", "turtlebot3_house.yaml"), help="SLAM map .yaml")
    ap.add_argument("--plans", help="waypoints folder (default: nav2/plans/<map name>, written by plan_house.py)")
    ap.add_argument("--algorithms", nargs="+", choices=list(ph.METHODS), default=list(ph.METHODS))
    ap.add_argument("--goals", nargs="+", help="goal names (default: every goal in the plans folder)")
    ap.add_argument("--continuity", type=int, choices=[2, 3], default=3)
    ap.add_argument("--margin", type=float, default=0.15, help="refinement: curve closer than this to non-free (m)")
    ap.add_argument("--max-rounds", type=int, default=8, help="refinement rounds at most (0: none)")
    ap.add_argument("--v-max", type=float, default=v0, help=f"speed limit (m/s), default {v0}")
    ap.add_argument("--a-max", type=float, default=a0, help=f"acceleration limit (m/s^2), default {a0}")
    ap.add_argument("--v-ref", type=float, default=r0, help=f"segment time T = alpha * d / v_ref, default {r0}")
    for args, kwargs in (extra_args or []):
        ap.add_argument(*args, **kwargs)
    ap.add_argument("--out", help=f"output folder (default nav2/{out_root}/<map name>[_settings])")
    if controller == "QP":                  # the QP's solver options; defaults at the top of this file
        g = ap.add_argument_group("QP solver (defaults: OSQP_EPS and OSQP_MAX_ITER at the top of this file)")
        g.add_argument("--qp-solver", choices=["osqp", "osqp-only", "clarabel"], default="osqp",
                       help="osqp: OSQP (an interior-point solver only if OSQP does not reach its accuracy); "
                            "osqp-only: OSQP alone, its result kept even when it stops at --osqp-max-iter; "
                            "clarabel: the interior-point solver only")
        g.add_argument("--osqp-eps", type=float, default=OSQP_EPS, help=f"OSQP accuracy, default {OSQP_EPS}")
        g.add_argument("--osqp-max-iter", type=int, default=OSQP_MAX_ITER, help=f"OSQP step cap, default {OSQP_MAX_ITER}")
    else:                                   # the SOCP's; defaults at the top of socp_house.py (solver_defaults)
        sd = solver_defaults
        g = ap.add_argument_group("SOCP solver (defaults: SOCP_TOL, SAMPLES, ALPHA_TOL, SOCP_MAX_ITER at the top of socp_house.py)")
        g.add_argument("--socp-tol", "--clarabel-tol", dest="socp_tol", type=float, default=sd["socp_tol"],
                       help=f"solver accuracy, default {sd['socp_tol']}")
        g.add_argument("--samples", type=int, default=sd["samples"],
                       help=f"points per segment where ||v|| and ||a|| are constrained, default {sd['samples']}")
        g.add_argument("--alpha-tol", type=float, default=sd["alpha_tol"],
                       help=f"the bisection on alpha stops when its bracket is narrower than this, default {sd['alpha_tol']}")
        g.add_argument("--socp-max-iter", "--clarabel-max-iter", dest="socp_max_iter", type=int,
                       default=sd["socp_max_iter"], help=f"solver steps per SOCP solve, default {sd['socp_max_iter']}")
    a = ap.parse_args()
    if controller == "QP":
        qpm.QP_SOLVER.update(first=a.qp_solver, osqp_eps=a.osqp_eps, osqp_max_iter=a.osqp_max_iter)
    else:
        import socp_any_map
        socp_any_map.set_solver(a.socp_tol, a.samples, a.alpha_tol, a.socp_max_iter)
    qpm.V_MAX, qpm.A_MAX, qpm.V_REF = a.v_max, a.a_max, a.v_ref        # the QP and the checks read these

    house = HouseMap(a.map)
    name = os.path.splitext(os.path.basename(a.map))[0]
    plans = a.plans or os.path.join(ph.HERE, "plans", name)
    if not os.path.isdir(plans):
        raise SystemExit(f"no waypoints in {plans}: run  python plan_house.py --map {a.map}  first")
    goals = a.goals or sorted({os.path.basename(f)[:-4] for f in glob.glob(os.path.join(plans, "*", "*.csv"))})
    tag = tag_extra(a) if callable(tag_extra) else tag_extra
    tag += "" if (a.v_max, a.a_max, a.v_ref) == defaults else f"_v{a.v_max:g}_a{a.a_max:g}_vref{a.v_ref:g}"
    out = a.out or os.path.join(ph.HERE, out_root, name + tag)
    os.makedirs(out, exist_ok=True)
    solver = solver_for(a)
    print(f"{name}: {controller}, limits |v| <= {a.v_max}, |a| <= {a.a_max}, v_ref {a.v_ref}; waypoints from {plans}\n")

    runs = []
    for goal in goals:
        for short in a.algorithms:
            f = os.path.join(plans, short, goal + ".csv")
            if not os.path.exists(f):
                continue
            label, color = ph.METHODS[short]
            wp0 = np.loadtxt(f, delimiter=",", skiprows=1, ndmin=2)
            try:
                wp, traj, rounds = qpm.with_refinement(None, wp0, a.margin, a.continuity, a.max_rounds,
                                                       solver=solver, free=house.free)
            except RuntimeError as e:
                print(f"{goal:<20} {label:<22} {controller} infeasible ({e}), left out")
                continue
            m, samples = evaluate(house, wp, traj, rounds)
            if hasattr(traj, "alpha"):
                m = {"alpha": round(float(traj.alpha), 4), **m}
            runs.append(dict(goal=goal, short=short, label=label, color=color, wp=wp, m=m, samples=samples))
            os.makedirs(os.path.join(out, short), exist_ok=True)
            np.savetxt(os.path.join(out, short, goal + "_waypoints.csv"), wp, delimiter=",", header="x,y",
                       comments="", fmt="%.4f")
            t, pos, vel, acc, _ = samples
            np.savetxt(os.path.join(out, short, goal + "_trajectory.csv"), np.column_stack([t, pos, vel, acc]),
                       delimiter=",", header="t,x,y,vx,vy,ax,ay", comments="", fmt="%.10g")
            alpha = f"alpha {m['alpha']:.3f}  " if "alpha" in m else ""
            print(f"{goal:<20} {label:<22} {alpha}{m['total_time_s']:6.1f} s  peak |v| {m['peak_speed']:.3f}  "
                  f"|a| {m['peak_acc']:.3f}  refined {rounds}x  clearance {m['min_clearance_m']:.2f} m  {qpm.verdict(m)}")
        print()
    if not runs:
        raise SystemExit(f"no {controller} trajectory")

    with open(os.path.join(out, "summary.csv"), "w", newline="") as f:
        settings = dict(map=name, controller=controller, v_max=a.v_max, a_max=a.a_max, v_ref=a.v_ref,
                        continuity=a.continuity, margin=a.margin, **{k: getattr(a, k) for k in ("alpha", "socp_alpha")
                                                                     if hasattr(a, k)},
                        **{k: getattr(a, k) for k in ("qp_solver", "osqp_eps", "osqp_max_iter", "socp_tol", "samples",
                                                      "alpha_tol", "socp_max_iter") if hasattr(a, k)})
        w = csv.DictWriter(f, [*settings, "goal", "method", *runs[0]["m"]])
        w.writeheader()
        w.writerows({**settings, "goal": r["goal"], "method": r["label"], **r["m"]} for r in runs)
    goals = [g for g in goals if any(r["goal"] == g for r in runs)]
    setting = f"{controller}, |v| ≤ {a.v_max:g}, |a| ≤ {a.a_max:g}, T = α·d/{a.v_ref:g}"
    plot_paths(house, runs, goals, controller, f"{name}: {setting}", os.path.join(out, "paths.png"))
    plot_profiles(runs, goals, controller, f"{name}: speed and acceleration of the {controller} trajectories "
                  "(true norms, red dashed: limits)", os.path.join(out, "profiles.png"))
    plot_comparison(runs, goals, f"{name}: {controller} on each planner's waypoints ({setting})",
                    os.path.join(out, "comparison.png"))
    print("written to", out)


def main():
    run_house("QP", lambda a: (lambda w: qpm.solve(w, a.continuity, a.alpha)), DEFAULT_LIMITS,
              extra_args=[(("--alpha",), dict(type=float, default=1.0,
                                               help="time scale: T = alpha * d / v_ref (1 = the paper)"))],
              out_root="qp_house", tag_extra=lambda a: "" if a.alpha == 1 else f"_alpha{a.alpha:g}")


if __name__ == "__main__":
    main()
