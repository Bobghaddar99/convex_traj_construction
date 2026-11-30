"""Paper A* waypoints: minimum-snap QP vs adaptive-time SOCP at a fixed alpha.

Both use the collision-aware refinement and evaluation of rrt_star_socp.py.

Run:     python astar_qp_vs_socp.py [--alpha 1] [--timing nominal|trapezoid]
         nominal (default): SOCP Tbar_i = d_i / 0.2 m/s, as the QP. An infeasible alpha is
         solved without the |v|, |a| limits (see the over_pct columns).
Output:  path/results/astar_qp_vs_socp_alpha<a>[_trapezoid]/
             comparison.png   map, |v| and |a| against time
             summary.txt/csv  one row per method
"""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import rrt_star_planner as planner
import rrt_star_socp as socp
from rrt_star_plots import draw_map
from rrt_star_qp import A_MAX, V_MAX, with_refinement

KEYS = ["waypoints", "total_time", "snap_cost", "peak_speed", "speed_over_pct", "peak_acc",
        "acc_over_pct", "time_in_obstacles", "min_clearance", "refinement_rounds"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--alpha", type=float, default=1.0)
    ap.add_argument("--margin", type=float, default=0.15)
    ap.add_argument("--timing", choices=["nominal", "trapezoid"], default="nominal")
    args = ap.parse_args()
    socp.FIXED_ALPHA, socp.TIMING, socp.ALLOW_VIOLATION = args.alpha, args.timing, True
    out = Path(__file__).resolve().parent / "results" / (
        f"astar_qp_vs_socp_alpha{args.alpha:g}" + ("_trapezoid" if args.timing == "trapezoid" else ""))
    out.mkdir(parents=True, exist_ok=True)

    a_wp, a_time, _ = planner.astar_paper()
    res = {}
    for method, solve in socp.SOLVERS.items():
        wp, traj, rounds = with_refinement(a_wp, args.margin, solve)
        res[method] = dict(wp=wp, traj=traj, row=socp.evaluate(method, wp, traj, a_time, rounds))

    # table
    labels = {"QP": "A* + QP", "SOCP": f"A* + SOCP (alpha={args.alpha:g})"}
    widths = [24] + [max(10, len(k) + 1) for k in KEYS]
    lines = [f"Paper Figure 9 map, A* waypoints. SOCP {args.timing} timing. "
             f"Limits {V_MAX} m/s, {A_MAX} m/s^2.", "",
             "".join(f"{c:>{w}}" for c, w in zip(["method"] + KEYS, widths))]
    for m in res:
        r = res[m]["row"]
        lines.append("".join(f"{c:>{w}}" for c, w in
                             zip([labels[m]] + [f"{r[k]:.4g}" for k in KEYS], widths)))
    q, s = res["QP"]["row"], res["SOCP"]["row"]
    lines += ["", f"SOCP time saving vs QP: {q['total_time'] - s['total_time']:.2f} s "
                  f"({100 * (1 - s['total_time'] / q['total_time']):.1f}%)"]
    text = "\n".join(lines)
    (out / "summary.txt").write_text(text + "\n")
    socp.write_csv(out / "summary.csv", [dict(method=labels[m], **{k: res[m]["row"][k] for k in KEYS})
                                         for m in res])
    print(text)

    # figure
    fig = plt.figure(figsize=(14, 6.5))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.3])
    ax_map = fig.add_subplot(gs[:, 0])
    ax_v, ax_a = fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, 1])
    draw_map(ax_map)
    ax_map.plot(*a_wp.T, "k--", lw=0.8, alpha=0.5, label="A* waypoints")
    for m, color in socp.COLORS.items():
        traj, r = res[m]["traj"], res[m]["row"]
        t, pos, vel, acc, _ = traj.sample(per_seg=200)
        ax_map.plot(*pos.T, c=color, lw=2.2, label=f"{labels[m]}: {r['total_time']:.1f} s")
        ax_map.scatter(*res[m]["wp"][1:-1].T, s=22, facecolors="none", edgecolors=color, zorder=5)
        ax_v.plot(t, np.hypot(*vel.T), c=color, label=f"{labels[m]} (peak {r['peak_speed']:.3f})")
        ax_a.plot(t, np.hypot(*acc.T), c=color, label=f"{labels[m]} (peak {r['peak_acc']:.3f})")
    ax_map.legend(loc="lower right", fontsize=8)
    ax_map.set_title("Trajectories")
    for ax, lim, lab in ((ax_v, V_MAX, "|v| (m/s)"), (ax_a, A_MAX, "|a| (m/s²)")):
        ax.axhline(lim, color="black", ls="--", lw=0.8, label="limit")
        ax.set_ylabel(lab)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="upper right")
    ax_a.set_xlabel("time (s)")
    fig.suptitle(f"Paper A* waypoints: QP vs SOCP (alpha = {args.alpha:g}, {args.timing} timing)")
    fig.tight_layout()
    fig.savefig(out / "comparison.png", dpi=150)
    print(f"\nResults written to {out}")


if __name__ == "__main__":
    main()
