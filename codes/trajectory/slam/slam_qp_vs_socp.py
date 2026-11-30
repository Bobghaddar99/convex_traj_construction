"""TurtleBot3 house SLAM map: Diagonal-A* + QP vs Diagonal-A* + SOCP at a fixed alpha.

Same solvers and evaluation as compare.py, one figure per route (map, |v|, |a|).

Run:     python slam_qp_vs_socp.py [--alpha 1 | --alpha min] [--timing trapezoid|nominal]
         --timing nominal (default): SOCP base durations Tbar_i = d_i / 0.2 m/s (same as the QP),
         trapezoid: stop at every waypoint. --alpha min: smallest feasible alpha.
         --allow-violation: if the fixed alpha is infeasible, solve without the |v|, |a|
         limits and report how far they are exceeded.
Output:  slam/results/qp_vs_socp_alpha<a>[_trapezoid]/
             <route>_comparison.png
             summary.txt, summary.csv
"""
import argparse
import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import compare

KEYS = ["alpha", "total_time_s", "snap_cost", "peak_speed", "speed_over_pct", "peak_accel",
        "accel_over_pct", "blocked_samples"]


def plot_route(case, sols, rows, alpha, out):
    labels = {"QP": "A* + QP", "SOCP": f"A* + SOCP (alpha={rows['SOCP']['alpha']:.3g})"}
    fig = plt.figure(figsize=(15, 6.5))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.4])
    ax_map = fig.add_subplot(gs[:, 0])
    ax_v, ax_a = fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, 1])
    case["draw"](ax_map)
    wp = case["waypoints"]
    ax_map.plot(*wp.T, "o--", color="tab:blue", ms=2.5, lw=0.8, label="Diagonal-A* waypoints")
    for m, sol in sols.items():
        r, c = rows[m], compare.COLORS[m]
        ax_map.plot(*sol["pos"].T, color=c, lw=2, label=f"{labels[m]}: {r['total_time_s']:.1f} s")
        if len(sol["blocked"]):
            ax_map.scatter(*sol["pos"][sol["blocked"]].T, color=c, marker="x", s=25, zorder=5)
        ax_v.plot(sol["t"], np.linalg.norm(sol["vel"], axis=1), color=c,
                  label=f"{labels[m]} (peak {r['peak_speed']:.3f})")
        ax_a.plot(sol["t"], np.linalg.norm(sol["acc"], axis=1), color=c,
                  label=f"{labels[m]} (peak {r['peak_accel']:.3f})")
    lo, hi = wp.min(axis=0) - 0.6, wp.max(axis=0) + 0.6
    ax_map.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), aspect="equal",
               xlabel="x (m)", ylabel="y (m)", title="Trajectories")
    ax_map.legend(loc="best", fontsize=8)
    for ax, lim, lab in ((ax_v, compare.V_MAX, "|v| (m/s)"), (ax_a, compare.A_MAX, "|a| (m/s²)")):
        ax.axhline(lim, color="black", ls="--", lw=0.8, label="limit")
        ax.set_ylabel(lab)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="upper right")
    ax_a.set_xlabel("time (s)")
    fig.suptitle(f"{case['title']}: QP vs SOCP ({alpha}, {compare.SOCP_TIMING} timing)")
    fig.tight_layout()
    fig.savefig(out / f"{case['name'].removeprefix('slam_')}_comparison.png", dpi=150)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--alpha", default="1", help="a number, or 'min' for the smallest feasible alpha")
    ap.add_argument("--timing", choices=["nominal", "trapezoid"], default="nominal")
    ap.add_argument("--allow-violation", action="store_true",
                    help="infeasible fixed alpha: solve without the |v|, |a| limits")
    args = ap.parse_args()
    compare.ALLOW_VIOLATION = args.allow_violation
    compare.FIXED_ALPHA = None if args.alpha == "min" else float(args.alpha)
    compare.SOCP_TIMING = args.timing
    tag = "min" if compare.FIXED_ALPHA is None else f"{compare.FIXED_ALPHA:g}"
    alpha_text = "smallest alpha" if compare.FIXED_ALPHA is None else f"alpha = {tag}"
    out = Path(__file__).resolve().parent / "results" / (
        f"qp_vs_socp_alpha{tag}" + ("_trapezoid" if args.timing == "trapezoid" else ""))
    out.mkdir(parents=True, exist_ok=True)

    all_rows = []
    for case in compare.load_cases():
        if not case["name"].startswith("slam_"):
            continue
        print(f"Solving {case['name']} ...")
        sols = {"QP": compare.solve_qp(case), "SOCP": compare.solve_socp(case)}
        rows = {m: compare.evaluate(case, m, s) for m, s in sols.items()}
        plot_route(case, sols, rows, alpha_text, out)
        all_rows += rows.values()

    with open(out / "summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["case", "method"] + KEYS, extrasaction="ignore")
        w.writeheader()
        w.writerows(all_rows)
    widths = [24, 6] + [max(10, len(k) + 1) for k in KEYS]
    lines = [f"TurtleBot3 house SLAM map, Diagonal-A* routes. SOCP {alpha_text}, {args.timing} timing"
             + (f" ({compare.REFERENCE_SPEED} m/s)" if args.timing == "nominal" else "") + ". "
             f"Limits {compare.V_MAX} m/s, {compare.A_MAX} m/s^2.", "",
             "".join(f"{c:>{w}}" for c, w in zip(["route", "method"] + KEYS, widths))]
    for r in all_rows:
        cells = [r["case"].removeprefix("slam_"), r["method"]] + [f"{r[k]:.4g}" if r[k] != "" else "-" for k in KEYS]
        lines.append("".join(f"{c:>{w}}" for c, w in zip(cells, widths)))
    text = "\n".join(lines)
    (out / "summary.txt").write_text(text + "\n")
    print("\n" + text + f"\n\nResults written to {out}")


if __name__ == "__main__":
    main()
