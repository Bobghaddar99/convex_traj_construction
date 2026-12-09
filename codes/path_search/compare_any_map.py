"""QP vs SOCP vs DWA (paper settings) vs DWA (tuned weights) on any grid map, for every waypoint method.

For each waypoint method (Dijkstra, Euclidean A*, Manhattan A*, Diagonal A*, RRT*) the SAME
waypoints are followed four ways:
    QP          the paper's minimum-snap QP (qp_any_map.py): T_i = alpha * d_i / 0.2 m/s,
                per-axis limits 0.5 m/s, 0.2 m/s^2 at the junctions, refinement around obstacles
    SOCP        the adaptive-time SOCP (socp_any_map.py): true ||v||, ||a|| limits along every segment,
                smallest feasible alpha (or --socp-alpha), the same refinement
    DWA paper   Table 3 limits with the MATLAB sample's weights [0.1, 0.2, 0.1], 3 s
                (the paper gives no weights; dwa_any_map.py --weights original)
    DWA tuned   Table 3 limits with the weights chosen by dwa_tune_pure.py (--weights tuned)
All three are judged by the same rules: time to the goal, true peak |v| and |a| (vector norms)
against OTPWR's 0.5 m/s and 0.2 m/s^2, the largest |ax| or |ay|, time inside an obstacle square,
leaving the map, and the smallest clearance to an obstacle square. A DWA run that leaves the
map is measured up to that moment. DWA's own limits are 2 m/s and 0.5 m/s^2 (Table 3).

Run:
    python compare_any_map.py results/grid_map_1.txt
    python compare_any_map.py my_map.txt --algorithms diagonal rrt --alpha 0.8
Output, in results/compare_any_map/<map name>/ (or --out):
    <name>_comparison.png   one bar chart per measure; bars grouped by waypoint method
    <name>_profiles.png     |v| and |a| against time: one row per waypoint method, three controllers
    <name>_paths.png        one map per waypoint method with the three trajectories
    <name>_summary.csv      one row per waypoint method and controller
"""
import argparse
import csv
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from pathfinding.core.diagonal_movement import DiagonalMovement

import dwa_any_map as anymap
import qp_any_map as qpm
import socp_any_map as socpm
from replicate_5_1 import OUT_DIR, RRT_DEFAULTS, algorithms

dwa, common = anymap.dwa, anymap.common
V_LIM, A_LIM = qpm.V_MAX, qpm.A_MAX            # OTPWR limits used to judge every controller
# fixed colour per controller (categorical slots 1-3), never reassigned
CONTROLLERS = {"qp": ("QP", "#257de0"),
               "socp": ("SOCP", "#f2a600"),
               "dwa_paper": ("DWA paper (Table 3, sample weights)", "#f47230"),
               "dwa_tuned": ("DWA tuned weights", "#00b894")}
INK, MUTED, GRID, RED = "#0b0b0b", "#52514e", "#e1e0d9", "#d03b3b"


def run_qp(occ, wp, a, socp=False):
    # socp=True: the adaptive-time SOCP (smallest feasible alpha, or --socp-alpha), same refinement and checks
    solver = (lambda w: socpm.solve(w, a.socp_alpha)) if socp else None
    try:
        wp, traj, rounds = qpm.with_refinement(occ, wp, a.margin, a.continuity, a.max_rounds, a.alpha, solver)
    except RuntimeError:
        return None
    m, (t, pos, vel, acc, inside) = qpm.evaluate(occ, wp, traj, rounds)
    return dict(ok=m["time_in_obstacle_s"] == 0 and not m["left_map"], result=qpm.verdict(m),
                time=m["total_time_s"], t=t, pos=pos, speed=np.linalg.norm(vel, axis=1),
                acc=np.linalg.norm(acc, axis=1), axis_acc=np.abs(acc).max(axis=1),
                in_obstacle=m["time_in_obstacle_s"], left_map=m["left_map"])


def run_dwa(occ, wp, params, a):
    ob = np.column_stack(np.nonzero(occ)[::-1]).astype(float) + 0.5
    log = dwa.run_waypoints(wp, ob, kinematic=anymap.kinematic(), evalParam=params, obstacleR=common.OBSTACLE_R,
                            reach=a.reach, max_steps=a.max_steps)
    m, _ = common.evaluate(occ, wp, ob, log, a.reach)
    t, x, y, yaw, v = log[:, :5].T
    # velocity vector of each step: the position update uses the yaw from before the step
    d = wp[1] - wp[0]
    old_yaw = np.r_[np.arctan2(d[1], d[0]), yaw[:-1]]
    vx, vy = v * np.cos(old_yaw), v * np.sin(old_yaw)
    rate = lambda q: np.diff(np.r_[0.0, q]) / dwa.DT
    ax, ay = rate(vx), rate(vy)
    height, width = occ.shape
    out = np.flatnonzero((x < 0) | (x >= width) | (y < 0) | (y >= height))
    n = out[0] if len(out) else len(t)                       # measure up to leaving the map
    pos = np.column_stack([x, y])
    i, j = np.floor(y[:n]).astype(int), np.floor(x[:n]).astype(int)
    inside = occ[i, j] == 1
    ok = anymap.clean(m)
    return dict(ok=ok, result=common.verdict(m), time=m["time_s"] if m["goal_reached"] else None,
                t=t[:n], pos=pos[:n], speed=np.abs(v[:n]), acc=np.hypot(ax, ay)[:n],
                axis_acc=np.maximum(np.abs(ax), np.abs(ay))[:n],
                in_obstacle=round(float(inside.sum()) * dwa.DT, 2), left_map=bool(len(out)))


def measures(r, occ):
    if r is None:
        return None
    return dict(ok=r["ok"], result=r["result"], time_s=r["time"],
                peak_speed=round(float(r["speed"].max()), 4), peak_acc=round(float(r["acc"].max()), 4),
                peak_axis_acc=round(float(r["axis_acc"].max()), 4), time_in_obstacle_s=r["in_obstacle"],
                left_map=r["left_map"], min_clearance_m=round(float(qpm.clearance(occ, r["pos"]).min()), 3))


def plot_comparison(rows, methods, title, fname):
    panels = [("Time to goal (s)", "time_s", "{:.1f}", None),
              ("Peak |v| (m/s)", "peak_speed", "{:.2f}", V_LIM),
              ("Peak |a| (m/s²)", "peak_acc", "{:.2f}", A_LIM),
              ("Largest |ax| or |ay| (m/s²)", "peak_axis_acc", "{:.2f}", A_LIM),
              ("Time inside obstacles (s)", "time_in_obstacle_s", "{:.1f}", None),
              ("Smallest clearance (m)", "min_clearance_m", "{:.2f}", None)]
    n_ctrl = len(CONTROLLERS)
    group = n_ctrl + 1                                       # bars per method + one gap
    fig, axes = plt.subplots(2, 3, figsize=(16, 2 + 0.42 * group * len(methods) * 2), sharey=True)
    ys = {}
    for gi, (short, label) in enumerate(methods):
        for ci, key in enumerate(CONTROLLERS):
            ys[short, key] = -(gi * group + ci)
    for ax, (heading, key, fmt, limit) in zip(axes.flat, panels):
        values = [m[key] for m in rows.values() if m and m[key] is not None]
        top = max(values + [limit or 0]) or 1
        for (short, ckey), m in rows.items():
            y, color = ys[short, ckey], CONTROLLERS[ckey][1]
            if m is None:
                ax.text(0, y, f"  {CONTROLLERS[ckey][0]} infeasible at this alpha", va="center", fontsize=7.5, color=MUTED)
                continue
            if m[key] is None:                               # time to goal of a failed DWA run
                ax.text(0, y, f"  {m['result']}", va="center", fontsize=7.5, color=MUTED)
                continue
            ax.barh(y, m[key], height=0.8, color=color, edgecolor="white", linewidth=1.5)
            ax.text(m[key] + 0.02 * top, y, fmt.format(m[key]), va="center", fontsize=8, color=INK)
        if limit:
            ax.axvline(limit, c=RED, ls="--", lw=1.2)
        ax.set_xlim(0, 1.3 * top)
        ax.set_title(heading + ("   red dashed: OTPWR limit" if limit else ""), fontsize=10, color=INK, loc="left")
        ax.grid(axis="x", color=GRID, lw=.5)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(labelsize=8, colors=MUTED)
    centres = [-(gi * group + (n_ctrl - 1) / 2) for gi in range(len(methods))]
    for ax in axes[:, 0]:
        ax.set_yticks(centres, [label for _, label in methods], fontsize=9, color=INK)
    handles = [Line2D([], [], color=c, lw=8, label=lbl) for lbl, c in CONTROLLERS.values()]
    fig.legend(handles=handles, loc="lower center", ncol=len(handles), frameon=False, fontsize=10)
    fig.suptitle(title, fontsize=12)
    fig.tight_layout(rect=(0, .04, 1, .95))
    fig.savefig(fname, dpi=150)
    plt.close(fig)


def plot_profiles(traces, methods, title, fname):
    fig, axes = plt.subplots(len(methods), 2, figsize=(14, 2.6 * len(methods) + 1.2), squeeze=False)
    for row, (short, label) in zip(axes, methods):
        for ckey, (clabel, color) in CONTROLLERS.items():
            r = traces.get((short, ckey))
            if r is None:
                continue
            row[0].plot(r["t"], r["speed"], c=color, lw=1.4 if ckey in ("qp", "socp") else 0.9, label=clabel)
            row[1].plot(r["t"], r["acc"], c=color, lw=1.4 if ckey in ("qp", "socp") else 0.9, label=clabel)
        for ax, limit, unit in ((row[0], V_LIM, "|v| (m/s)"), (row[1], A_LIM, "|a| (m/s²)")):
            ax.axhline(limit, c=RED, ls="--", lw=1.4)
            ax.annotate(f"OTPWR limit {limit:g}", (1, limit), xycoords=("axes fraction", "data"), xytext=(-4, 4),
                        textcoords="offset points", ha="right", fontsize=8, color=RED)
            ax.set_ylabel(f"{label}\n{unit}", fontsize=8)
            ax.grid(color=GRID, lw=.5)
            ax.set_axisbelow(True)
            ax.spines[["top", "right"]].set_visible(False)
            ax.tick_params(labelsize=8, colors=MUTED)
    for ax in axes[-1]:
        ax.set_xlabel("time (s)")
    axes[0][0].set_title("Speed", fontsize=10)
    axes[0][1].set_title("Acceleration (vector norm)", fontsize=10)
    handles = [Line2D([], [], color=c, lw=2, label=lbl) for lbl, c in CONTROLLERS.values()]
    handles.append(Line2D([], [], color=RED, ls="--", lw=1.4, label="OTPWR limit"))
    fig.legend(handles=handles, loc="lower center", ncol=len(handles), frameon=False, fontsize=9)
    fig.suptitle(title, fontsize=12)
    fig.tight_layout(rect=(0, .03, 1, .96))
    fig.savefig(fname, dpi=150)
    plt.close(fig)


def plot_paths(traces, waypoints, methods, occ, title, fname):
    cols = min(3, len(methods))
    rows = -(-len(methods) // cols)
    fig, axes = plt.subplots(rows, cols, figsize=(5.2 * cols, 5.4 * rows + 1), squeeze=False)
    for ax in axes.flat[len(methods):]:
        ax.axis("off")
    for ax, (short, label) in zip(axes.flat, methods):
        qpm.draw_map(ax, occ)
        wp = waypoints[short]
        ax.plot(*wp.T, "o", mfc="none", mec=INK, ms=5, zorder=4)
        for ckey, (clabel, color) in CONTROLLERS.items():
            r = traces.get((short, ckey))
            if r is not None:
                ax.plot(*r["pos"].T, c=color, lw=1.8 if ckey in ("qp", "socp") else 1.2, zorder=3)
        ax.plot(*wp[0], "*", c="#2a78d6", ms=14, zorder=6)
        ax.plot(*wp[-1], "*", c=INK, ms=14, zorder=6)
        ax.set_title(label, fontsize=10, color=INK)
    handles = [Line2D([], [], color=c, lw=2, label=lbl) for lbl, c in CONTROLLERS.values()]
    handles.append(Line2D([], [], ls="", marker="o", mfc="none", mec=INK, label="waypoints"))
    fig.legend(handles=handles, loc="lower center", ncol=len(handles), frameon=False, fontsize=9)
    fig.suptitle(title, fontsize=12)
    fig.tight_layout(rect=(0, .05, 1, .95), h_pad=4.5)
    fig.savefig(fname, dpi=150)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description="QP vs SOCP vs DWA (paper) vs DWA (tuned) on any grid map, every waypoint "
                                             "method. Map files as dwa_any_map.py; cells are 1 m.")
    ap.add_argument("map", help=".txt grid or .json obstacle cells")
    ap.add_argument("--key", help="which map inside a .json holding several (e.g. paper_maps.json: 1 or 2)")
    ap.add_argument("--start", type=int, nargs=2, metavar=("X", "Y"))
    ap.add_argument("--goal", type=int, nargs=2, metavar=("X", "Y"))
    ap.add_argument("--algorithms", nargs="+", choices=list(anymap.SEARCHES), default=list(anymap.SEARCHES))
    ap.add_argument("--diagonal", default="only_when_no_obstacle",
                    choices=["always", "only_when_no_obstacle", "if_at_most_one_obstacle"])
    ap.add_argument("--p", type=float, default=0.001)
    ap.add_argument("--repeats", type=int, default=5, help="timing repetitions per grid search")
    ap.add_argument("--rrt-seed", type=int, default=RRT_DEFAULTS["seed"])
    ap.add_argument("--rrt-iters", type=int, default=RRT_DEFAULTS["iters"])
    ap.add_argument("--rrt-margin", type=float, default=RRT_DEFAULTS["margin"])
    ap.add_argument("--max-seg", type=float, default=RRT_DEFAULTS["max_seg"])
    ap.add_argument("--alpha", type=float, default=1.0, help="QP time scale: T_i = alpha * d_i / 0.2 m/s")
    ap.add_argument("--socp-alpha", type=float, default=None,
                    help="SOCP time scale (default: the smallest feasible alpha, found by bisection)")
    ap.add_argument("--continuity", type=int, choices=[2, 3], default=3)
    ap.add_argument("--margin", type=float, default=0.15, help="QP refinement margin (m)")
    ap.add_argument("--max-rounds", type=int, default=8, help="QP refinement rounds (0: the paper's QP only)")
    ap.add_argument("--reach", type=float, default=0.37, help="DWA: waypoint reached within this (m)")
    ap.add_argument("--max-steps", type=int, default=common.MAX_STEPS, help="DWA steps of 0.1 s")
    ap.add_argument("--v-max", type=float, default=qpm.V_MAX, help="speed limit for the QP and for judging (m/s)")
    ap.add_argument("--a-max", type=float, default=qpm.A_MAX, help="acceleration limit for the QP and for judging (m/s^2)")
    ap.add_argument("--v-ref", type=float, default=qpm.V_REF, help="QP segment times T = alpha * d / v_ref (m/s)")
    ap.add_argument("--dwa-v-max", type=float, default=anymap.V_MAX, help="DWA's own largest speed (m/s), Table 3: 2")
    ap.add_argument("--dwa-w-max", type=float, default=anymap.W_MAX, help="DWA's largest angular speed (rad/s), Table 3: 0.35")
    ap.add_argument("--dwa-a-max", type=float, default=anymap.A_MAX, help="DWA's largest acceleration (m/s^2), Table 3: 0.5")
    ap.add_argument("--dwa-dw-max", type=float, default=anymap.DW_MAX, help="DWA's largest angular acceleration, Table 3: 0.87")
    ap.add_argument("--out", help="output folder (default results/compare_any_map/<map name>)")
    import solver_settings                  # --qp-solver, --clarabel-tol, --alpha-tol, --samples, ...
    solver_settings.add_arguments(ap)
    a = ap.parse_args()
    solver_settings.apply(a)
    anymap.V_MAX, anymap.W_MAX, anymap.A_MAX, anymap.DW_MAX = a.dwa_v_max, a.dwa_w_max, a.dwa_a_max, a.dwa_dw_max
    global V_LIM, A_LIM                 # the QP solves with these limits and every controller is judged by them
    qpm.V_MAX, qpm.A_MAX, qpm.V_REF = a.v_max, a.a_max, a.v_ref
    socpm.V_MAX, socpm.A_MAX, socpm.V_REF = a.v_max, a.a_max, a.v_ref     # the SOCP uses the same limits
    V_LIM, A_LIM = a.v_max, a.a_max

    occ, start, goal = anymap.load_map(a.map, a.key)
    height, width = occ.shape
    start = tuple(a.start or start or (0, 0))
    goal = tuple(a.goal or goal or (width - 1, height - 1))
    for label, (x, y) in (("start", start), ("goal", goal)):
        if not (0 <= x < width and 0 <= y < height) or occ[y, x]:
            raise SystemExit(f"{label} {x, y} is outside the map or an obstacle cell")
    name = os.path.splitext(os.path.basename(a.map))[0] + (f"_{a.key}" if a.key else "")
    default_limits = (a.v_max, a.a_max, a.v_ref) == qpm.DEFAULT_LIMITS
    tag = ("" if a.alpha == 1 else f"_alpha{a.alpha:g}") + ("" if a.socp_alpha is None else f"_socp{a.socp_alpha:g}") + \
          ("" if default_limits else f"_v{a.v_max:g}_a{a.a_max:g}_vref{a.v_ref:g}") + \
          ("" if tuple(anymap.kinematic()[:4]) == anymap.DEFAULT_KINEMATIC else
           "_dwa" + "_".join(f"{x:g}" for x in anymap.kinematic()[:4]))
    out = a.out or os.path.join(OUT_DIR, "compare_any_map", name + tag)
    os.makedirs(out, exist_ok=True)

    dwa.RANGE_MODE = "matlab"
    finders = algorithms(getattr(DiagonalMovement, a.diagonal), a.p)
    weights = {"dwa_paper": anymap.eval_params("original"), "dwa_tuned": anymap.eval_params("tuned")}
    print(f"{name}: {width} x {height} cells; limits |v| <= {V_LIM:g} m/s, |a| <= {A_LIM:g} m/s^2; "
          f"QP alpha {a.alpha:g}, SOCP {'smallest feasible alpha' if a.socp_alpha is None else f'alpha {a.socp_alpha:g}'}, "
          f"v_ref {a.v_ref:g}; DWA limits [v, w, a, dw] = {anymap.kinematic()[:4]}; "
          f"DWA paper {weights['dwa_paper']}, "
          f"tuned {weights['dwa_tuned']}\n")

    methods, waypoints, traces, rows = [], {}, {}, {}
    for short in a.algorithms:
        label = anymap.SEARCHES[short][0]
        wp, _, _, _ = anymap.plan(short, occ, start, goal, finders, a)
        if wp is None:
            print(f"{label}: no path, left out\n")
            continue
        methods.append((short, label))
        waypoints[short] = wp
        traces[short, "qp"] = run_qp(occ, wp, a)
        traces[short, "socp"] = run_qp(occ, wp, a, socp=True)
        for ckey in ("dwa_paper", "dwa_tuned"):
            traces[short, ckey] = run_dwa(occ, wp, weights[ckey], a)
        for ckey in CONTROLLERS:
            rows[short, ckey] = measures(traces[short, ckey], occ)
            m = rows[short, ckey]
            shown = f"{CONTROLLERS[ckey][0]} infeasible at this alpha" if m is None else (
                f"{'✓' if m['ok'] else '✗'} {m['result']:<40} peak |v| {m['peak_speed']:.2f}  |a| {m['peak_acc']:.2f}")
            print(f"{label:<22} {CONTROLLERS[ckey][0]:<36} {shown}")
        print()
    if not methods:
        raise SystemExit("no waypoint method found a path")

    with open(os.path.join(out, f"{name}_summary.csv"), "w", newline="") as f:
        fields = ["method", "controller", "ok", "result", "time_s", "peak_speed", "peak_acc", "peak_axis_acc",
                  "time_in_obstacle_s", "left_map", "min_clearance_m"]
        w = csv.DictWriter(f, fields)
        w.writeheader()
        for (short, ckey), m in rows.items():
            base = dict(method=anymap.SEARCHES[short][0], controller=CONTROLLERS[ckey][0])
            w.writerow({**base, **(m or dict(result=f"{CONTROLLERS[ckey][0]} infeasible"))})

    socp_text = "SOCP smallest alpha" if a.socp_alpha is None else f"SOCP alpha {a.socp_alpha:g}"
    setting = f"QP alpha {a.alpha:g}, {socp_text}, DWA reach {a.reach:g} m"
    plot_comparison(rows, methods, f"{name}: QP vs SOCP vs DWA on the same waypoints ({setting})",
                    os.path.join(out, f"{name}_comparison.png"))
    plot_profiles(traces, methods, f"{name}: speed and acceleration, QP vs SOCP vs DWA (DWA cut where it leaves the map)",
                  os.path.join(out, f"{name}_profiles.png"))
    plot_paths(traces, waypoints, methods, occ, f"{name}: the three trajectories on each method's waypoints",
               os.path.join(out, f"{name}_paths.png"))
    print("written to", out)


if __name__ == "__main__":
    main()
