"""QP vs SOCP vs DWA (paper) vs DWA (tuned) over MANY random maps: success rates and averages.

For each random map (replicate_5_1.random_grid_map, the paper's generator) and each waypoint
method, the four trajectories of compare_any_map.py are computed with its code, unchanged:
    QP          paper's minimum-snap QP, T_i = alpha * d_i / v_ref
    SOCP        adaptive-time SOCP, smallest feasible alpha
    DWA paper   Table 3 limits, the MATLAB sample's weights
    DWA tuned   Table 3 limits, the tuned weights
and judged by the same rules: reaches the goal without collision or leaving the map ("success"),
and true peak |v|, |a| within the limits (1% tolerance: the SOCP checks 20 points per segment).

Seeds: 1000.. by default, the same unseen test maps as dwa_tune_pure.py (never used for tuning).

Run:
    python batch_any_map.py --n-maps 5                       # quick try, all five waypoint methods
    python batch_any_map.py --n-maps 100                     # all five methods (about 1.5 h)
    python batch_any_map.py --n-maps 100 --algorithms diagonal   # Diagonal A* only, the paper's (about 18 min)
Output, in results/batch_any_map/<settings>/:
    per_map.csv      one row per map, waypoint method and trajectory (written as it goes)
    summary.csv      per waypoint method and trajectory: rates and means
    summary.png      success rate, within-limit rate and mean time to goal
    distributions.png  time to goal, peak |v| and peak |a| of every map, with the limits dashed
"""
import argparse
import csv
import os
import time
import types

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from pathfinding.core.diagonal_movement import DiagonalMovement

import compare_any_map as cmp
from replicate_5_1 import OUT_DIR, RRT_DEFAULTS, algorithms, random_grid_map

anymap, qpm, socpm, common = cmp.anymap, cmp.qpm, cmp.socpm, cmp.common
TOL = 1.01                      # within a limit: peak <= 1.01 * limit (the SOCP checks 20 points per segment;
                                # between them its true peak can be up to ~0.6% higher)
INK, MUTED, GRID, RED = cmp.INK, cmp.MUTED, cmp.GRID, cmp.RED


def summarize(rows, methods):
    out = []
    for short in methods:
        for ckey, (clabel, _) in cmp.CONTROLLERS.items():
            rs = [r for r in rows if r["method_key"] == short and r["controller_key"] == ckey]
            if not rs:
                continue
            solved = [r for r in rs if r["solved"]]
            ok = [r for r in solved if r["ok"]]
            within = [r for r in solved if r["within_limits"]]
            both = [r for r in ok if r["within_limits"]]
            times = [r["time_s"] for r in ok]
            out.append(dict(
                method=anymap.SEARCHES[short][0], controller=clabel, maps=len(rs),
                solved=len(solved), success=len(ok), within_limits=len(within), success_and_within=len(both),
                success_pct=round(100 * len(ok) / len(rs), 1),
                within_limits_pct=round(100 * len(within) / len(rs), 1),
                success_and_within_pct=round(100 * len(both) / len(rs), 1),
                mean_time_s=round(float(np.mean(times)), 2) if times else None,
                median_time_s=round(float(np.median(times)), 2) if times else None,
                mean_peak_speed=round(float(np.mean([r["peak_speed"] for r in solved])), 3) if solved else None,
                mean_peak_acc=round(float(np.mean([r["peak_acc"] for r in solved])), 3) if solved else None,
                max_peak_acc=round(float(np.max([r["peak_acc"] for r in solved])), 3) if solved else None))
    return out


def plot_summary(summary, methods, title, fname):
    panels = [("Reaches the goal (no collision, stays on map) %", "success_pct", "{:.0f}%"),
              ("Peak |v| and |a| within the limits %", "within_limits_pct", "{:.0f}%"),
              ("Mean time to goal, successful runs (s)", "mean_time_s", "{:.1f}")]
    n_ctrl = len(cmp.CONTROLLERS)
    group = n_ctrl + 1
    labels = [anymap.SEARCHES[s][0] for s in methods]
    fig, axes = plt.subplots(1, 3, figsize=(16, 1.6 + 0.4 * group * len(methods) + 0.6), sharey=True, squeeze=False)
    for ax, (heading, key, fmt) in zip(axes[0], panels):
        values = [s[key] for s in summary if s[key] is not None]
        top = 100 if key.endswith("pct") else (max(values) if values else 1)
        for gi, label in enumerate(labels):
            for ci, (ckey, (clabel, color)) in enumerate(cmp.CONTROLLERS.items()):
                s = next((s for s in summary if s["method"] == label and s["controller"] == clabel), None)
                y = -(gi * group + ci)
                if s is None or s[key] is None:
                    ax.text(0, y, "  no successful run", va="center", fontsize=8, color=MUTED)
                    continue
                ax.barh(y, s[key], height=0.8, color=color, edgecolor="white", linewidth=1.5)
                ax.text(s[key] + 0.02 * top, y, fmt.format(s[key]), va="center", fontsize=9, color=INK)
        ax.set_xlim(0, 1.2 * top)
        ax.set_title(heading, fontsize=10, color=INK, loc="left")
        ax.grid(axis="x", color=GRID, lw=.5)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(labelsize=8, colors=MUTED)
    axes[0][0].set_yticks([-(gi * group + (n_ctrl - 1) / 2) for gi in range(len(labels))], labels, fontsize=9)
    handles = [Line2D([], [], color=c, lw=8, label=lbl) for lbl, c in cmp.CONTROLLERS.values()]
    fig.legend(handles=handles, loc="lower center", ncol=len(handles), frameon=False, fontsize=10)
    fig.suptitle(title, fontsize=12)
    fig.tight_layout(rect=(0, .08, 1, .92))
    fig.savefig(fname, dpi=150)
    plt.close(fig)


def plot_distributions(rows, methods, title, fname):
    """One box per trajectory and waypoint method; dots are the individual maps."""
    panels = [("Time to goal, successful runs (s)", "time_s", None, True),
              ("Peak |v| (m/s)", "peak_speed", cmp.V_LIM, False),
              ("Peak |a| (m/s²)", "peak_acc", cmp.A_LIM, False)]
    fig, axes = plt.subplots(len(methods), 3, figsize=(16, 3.2 * len(methods) + 1.2), squeeze=False)
    rng = np.random.default_rng(0)
    for row, short in zip(axes, methods):
        for ax, (heading, key, limit, only_ok) in zip(row, panels):
            for ci, (ckey, (clabel, color)) in enumerate(cmp.CONTROLLERS.items()):
                vals = [r[key] for r in rows if r["method_key"] == short and r["controller_key"] == ckey
                        and r["solved"] and (r["ok"] or not only_ok) and r[key] is not None]
                if not vals:
                    continue
                ax.boxplot(vals, positions=[ci], widths=0.5, vert=False, showfliers=False,
                           medianprops=dict(color=INK), boxprops=dict(color=color), whiskerprops=dict(color=color),
                           capprops=dict(color=color))
                ax.scatter(vals, ci + rng.uniform(-0.18, 0.18, len(vals)), s=10, color=color, alpha=0.6, lw=0)
            if limit is not None:
                ax.axvline(limit, c=RED, ls="--", lw=1.4)
                ax.text(limit, 1.0, f" limit {limit:g}", transform=ax.get_xaxis_transform(), color=RED,
                        fontsize=8, va="bottom")
            ax.set_yticks(range(len(cmp.CONTROLLERS)), [c[0] for c in cmp.CONTROLLERS.values()], fontsize=8)
            ax.invert_yaxis()
            ax.set_title(f"{anymap.SEARCHES[short][0]}: {heading}", fontsize=10, color=INK, loc="left", pad=12)
            ax.grid(axis="x", color=GRID, lw=.5)
            ax.set_axisbelow(True)
            ax.spines[["top", "right"]].set_visible(False)
            ax.tick_params(labelsize=8, colors=MUTED)
    fig.suptitle(title, fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(fname, dpi=150)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description="QP vs SOCP vs DWA over many random maps (see the top of this file).")
    ap.add_argument("--n-maps", type=int, default=100)
    ap.add_argument("--first-seed", type=int, default=1000, help="seeds first-seed .. first-seed + n-maps - 1")
    ap.add_argument("--size", type=int, default=10, help="cells per side")
    ap.add_argument("--density", type=float, default=0.25, help="obstacle probability per cell")
    ap.add_argument("--algorithms", nargs="+", choices=list(anymap.SEARCHES), default=list(anymap.SEARCHES),
                    help="waypoint methods (default: all five: dijkstra euclidean manhattan diagonal rrt)")
    ap.add_argument("--diagonal", default="only_when_no_obstacle",
                    choices=["always", "only_when_no_obstacle", "if_at_most_one_obstacle"])
    ap.add_argument("--alpha", type=float, default=1.0, help="QP time scale")
    ap.add_argument("--socp-alpha", type=float, default=None, help="SOCP time scale (default: smallest feasible)")
    ap.add_argument("--v-max", type=float, default=qpm.V_MAX, help="QP/SOCP limit and the judging limit (m/s)")
    ap.add_argument("--a-max", type=float, default=qpm.A_MAX, help="QP/SOCP limit and the judging limit (m/s^2)")
    ap.add_argument("--v-ref", type=float, default=qpm.V_REF, help="QP/SOCP base segment times d / v_ref")
    ap.add_argument("--reach", type=float, default=0.37, help="DWA: waypoint reached within this (m)")
    ap.add_argument("--out", help="output folder (default results/batch_any_map/<settings>)")
    import solver_settings                  # --qp-solver, --clarabel-tol, --alpha-tol, --samples, ...
    solver_settings.add_arguments(ap)
    a = ap.parse_args()
    solver_settings.apply(a)

    # the same settings compare_any_map.py uses
    qpm.V_MAX, qpm.A_MAX, qpm.V_REF = a.v_max, a.a_max, a.v_ref
    socpm.V_MAX, socpm.A_MAX, socpm.V_REF = a.v_max, a.a_max, a.v_ref
    cmp.V_LIM, cmp.A_LIM = a.v_max, a.a_max
    anymap.dwa.RANGE_MODE = "matlab"
    opts = types.SimpleNamespace(margin=0.15, continuity=3, max_rounds=8, alpha=a.alpha, socp_alpha=a.socp_alpha,
                                 reach=a.reach, max_steps=common.MAX_STEPS, diagonal=a.diagonal, repeats=1,
                                 rrt_seed=RRT_DEFAULTS["seed"], rrt_iters=RRT_DEFAULTS["iters"],
                                 rrt_margin=RRT_DEFAULTS["margin"], max_seg=RRT_DEFAULTS["max_seg"])
    weights = {"dwa_paper": anymap.eval_params("original"), "dwa_tuned": anymap.eval_params("tuned")}
    diag = getattr(DiagonalMovement, a.diagonal)
    finders = algorithms(diag, 0.001)
    size, start, goal = a.size, (0, 0), (a.size - 1, a.size - 1)

    name = f"{size}x{size}_d{a.density:g}_seeds{a.first_seed}-{a.first_seed + a.n_maps - 1}_" + "_".join(a.algorithms)
    out = a.out or os.path.join(OUT_DIR, "batch_any_map", name)
    os.makedirs(out, exist_ok=True)
    fields = ["seed", "method_key", "method", "controller_key", "controller", "solved", "ok", "within_limits",
              "result", "time_s", "peak_speed", "peak_acc", "peak_axis_acc", "time_in_obstacle_s", "left_map",
              "min_clearance_m"]
    per_map = open(os.path.join(out, "per_map.csv"), "w", newline="")
    writer = csv.DictWriter(per_map, fields)
    writer.writeheader()
    print(f"{a.n_maps} maps {size}x{size}, density {a.density}, seeds from {a.first_seed}; methods {a.algorithms}; "
          f"limits |v| <= {a.v_max}, |a| <= {a.a_max}\n")

    rows, t0 = [], time.perf_counter()
    for k, seed in enumerate(range(a.first_seed, a.first_seed + a.n_maps), 1):
        occ = random_grid_map(size, a.density, start, goal, np.random.default_rng(seed), diag)
        for short in a.algorithms:
            wp, _, _, _ = anymap.plan(short, occ, start, goal, finders, opts)
            if wp is None:
                continue
            traces = {"qp": cmp.run_qp(occ, wp, opts), "socp": cmp.run_qp(occ, wp, opts, socp=True),
                      "dwa_paper": cmp.run_dwa(occ, wp, weights["dwa_paper"], opts),
                      "dwa_tuned": cmp.run_dwa(occ, wp, weights["dwa_tuned"], opts)}
            for ckey, tr in traces.items():
                m = cmp.measures(tr, occ)
                row = dict(seed=seed, method_key=short, method=anymap.SEARCHES[short][0], controller_key=ckey,
                           controller=cmp.CONTROLLERS[ckey][0], solved=m is not None)
                if m is None:
                    row.update(ok=False, within_limits=False, result="infeasible", time_s=None, peak_speed=None,
                               peak_acc=None)
                else:
                    row.update(m, within_limits=m["peak_speed"] <= TOL * a.v_max and m["peak_acc"] <= TOL * a.a_max)
                rows.append(row)
                writer.writerow({f: row.get(f) for f in fields})
        per_map.flush()
        elapsed = time.perf_counter() - t0
        print(f"map {k}/{a.n_maps} (seed {seed}) done, {elapsed:.0f} s so far, "
              f"about {elapsed / k * (a.n_maps - k):.0f} s left", flush=True)
    per_map.close()

    summary = summarize(rows, a.algorithms)
    with open(os.path.join(out, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, summary[0].keys())
        w.writeheader()
        w.writerows(summary)
    head = (f"{'method':<20} {'trajectory':<36} {'success':>8} {'within lim':>10} {'both':>6} "
            f"{'mean time':>10} {'mean |v|':>9} {'mean |a|':>9}")
    print("\n" + head + "\n" + "-" * len(head))
    for s in summary:
        mt = "-" if s["mean_time_s"] is None else f"{s['mean_time_s']:.1f} s"
        print(f"{s['method']:<20} {s['controller']:<36} {s['success_pct']:>7.0f}% {s['within_limits_pct']:>9.0f}% "
              f"{s['success_and_within_pct']:>5.0f}% {mt:>10} {s['mean_peak_speed'] or 0:>9.3f} {s['mean_peak_acc'] or 0:>9.3f}")

    title = (f"{a.n_maps} random {size}x{size} maps (density {a.density:g}, seeds {a.first_seed}+): "
             f"limits |v| ≤ {a.v_max:g} m/s, |a| ≤ {a.a_max:g} m/s²")
    plot_summary(summary, a.algorithms, title, os.path.join(out, "summary.png"))
    plot_distributions(rows, a.algorithms, title + " (each dot is one map; red dashed: limit)",
                       os.path.join(out, "distributions.png"))
    print("\nwritten to", out)


if __name__ == "__main__":
    main()
