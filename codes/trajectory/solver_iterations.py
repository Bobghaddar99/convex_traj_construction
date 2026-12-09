"""Plot the two nested loops of the adaptive-time SOCP.

Outer loop   bisection on alpha (find_smallest_alpha). Each round solves one SOCP.
Inner loop   Clarabel's interior-point steps inside each of those solves.

The SOCP model and the bisection are the ones in adaptive_time.py, unchanged; this
script only wraps them to record what happens in every round and every step.

Figures
    outer_loop.png      alpha tried in each round (feasible / infeasible), the bracket
                        that holds the answer, and the number of Clarabel steps per round
    inner_loop.png      barrier weight mu and primal residual against Clarabel step,
                        one line per round
    speed_by_round.png  speed and |acceleration| of every feasible round's trajectory:
                        each smaller alpha pushes the profile closer to the limits

Run:     python solver_iterations.py [waypoints.csv] [--timing trapezoid|nominal] [--no-show]
Output:  path/results/solver_iterations/
"""
import argparse
import contextlib
import os
import sys
import tempfile
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D

from adaptive_time import (A_MAX, NOMINAL_SPEED, V_MAX, TimeScaledMinSnap, find_smallest_alpha,
                           load_waypoints, nominal_durations, trapezoid_durations)
from common import sample_trajectory, save_figure

OUT_DIR = Path(__file__).resolve().parent / "path" / "results" / "solver_iterations"

# Colors: rounds are ordered, so they use one blue ramp, light (early) -> dark (late).
# Feasible / infeasible are states: green / red, always paired with a marker shape and a label.
BLUE_RAMP = ["#84b9f3", "#6aabf1", "#519ced", "#338ced", "#257de0",
             "#2370cd", "#1b64be", "#1757ac", "#0f4a96", "#0e3d7e"]
GOOD, BAD = "#0aac23", "#dc3c3d"
LIMIT = "#dc3c3d"
GRID = "#e7e7e7"
COLUMNS = ("iter", "pcost", "dcost", "gap", "pres", "dres", "kt", "mu")


@contextlib.contextmanager
def capture_stdout_fd():
    """Capture stdout and stderr at the file-descriptor level, so Clarabel's Rust output
    (stdout) and cvxpy's verbose log (stderr) are both caught instead of printed."""
    sys.stdout.flush()
    sys.stderr.flush()
    saved = {fd: os.dup(fd) for fd in (1, 2)}
    with tempfile.TemporaryFile(mode="w+") as tmp:
        for fd in saved:
            os.dup2(tmp.fileno(), fd)
        log = {}
        try:
            yield log
        finally:
            sys.stdout.flush()
            sys.stderr.flush()
            for fd, copy in saved.items():
                os.dup2(copy, fd)
                os.close(copy)
            tmp.seek(0)
            log["text"] = tmp.read()


def parse_clarabel_log(text):
    """Rows of Clarabel's iteration table as dicts, plus its final status."""
    rows, status = [], "?"
    for line in text.splitlines():
        parts = line.split()
        if len(parts) >= len(COLUMNS) and parts[0].isdigit():
            try:
                rows.append({"iter": int(parts[0]),
                             **{k: float(v) for k, v in zip(COLUMNS[1:], parts[1:len(COLUMNS)])}})
            except ValueError:
                pass
        if "Terminated with status" in line:
            status = line.split("=")[-1].strip()
    return rows, status


def record_rounds(model):
    """Wrap model so every solve(alpha) is logged. Returns the list that fills up."""
    rounds = []
    problem_solve, model_solve = model.problem.solve, model.solve

    def logged_problem_solve(*args, **kwargs):
        with capture_stdout_fd() as log:
            result = problem_solve(*args, verbose=True, **kwargs)
        steps, status = parse_clarabel_log(log["text"])
        rounds.append(dict(steps=steps, clarabel_status=status))
        return result

    def logged_model_solve(alpha):
        coeffs = model_solve(alpha)
        rounds[-1].update(alpha=alpha, coeffs=coeffs, feasible=coeffs is not None)
        return coeffs

    model.problem.solve = logged_problem_solve
    model.solve = logged_model_solve
    return rounds


def round_colors(n):
    idx = np.linspace(0, len(BLUE_RAMP) - 1, n).round().astype(int) if n > 1 else [len(BLUE_RAMP) - 1]
    return [BLUE_RAMP[i] for i in idx]


def style(ax):
    ax.grid(color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)


def plot_outer_loop(rounds, alpha_final):
    k = np.arange(1, len(rounds) + 1)
    alphas = np.array([r["alpha"] for r in rounds])
    feasible = np.array([r["feasible"] for r in rounds])

    # The answer lies between the largest infeasible and the smallest feasible alpha so far.
    low = [max([a for a, f in zip(alphas[:i + 1], feasible[:i + 1]) if not f], default=np.nan)
           for i in range(len(rounds))]
    high = [min([a for a, f in zip(alphas[:i + 1], feasible[:i + 1]) if f], default=np.nan)
            for i in range(len(rounds))]

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(8, 7),
                                   gridspec_kw=dict(height_ratios=[2, 1]))
    ax1.fill_between(k, low, high, step="mid", color=BLUE_RAMP[0], alpha=0.35, linewidth=0,
                     label="Bracket holding the answer")
    ax1.plot(k, alphas, color="#9a9a9a", linewidth=1, zorder=2)
    ax1.scatter(k[feasible], alphas[feasible], s=60, marker="o", color=GOOD, zorder=3,
                edgecolor="white", linewidth=1.5, label="Feasible: try smaller α")
    ax1.scatter(k[~feasible], alphas[~feasible], s=70, marker="X", color=BAD, zorder=3,
                edgecolor="white", linewidth=1.5, label="Infeasible: try larger α")
    ax1.axhline(alpha_final, color="#474747", linestyle="--", linewidth=1)
    ax1.annotate(f"α* = {alpha_final:.4f}", (k[-1], alpha_final), xytext=(0, 8),
                 textcoords="offset points", ha="right", color="#474747")
    ax1.set(ylabel="α tried", title="Outer loop: bisection on α (one SOCP solve per round)")
    ax1.legend(loc="upper right", frameon=False)

    steps = [len(r["steps"]) for r in rounds]
    ax2.bar(k, steps, width=0.6, color=[GOOD if f else BAD for f in feasible])
    ax2.set(xlabel="Round", ylabel="Clarabel steps", title="Inner loop length in each round")
    ax2.set_xticks(k)
    for ax in (ax1, ax2):
        style(ax)
    fig.tight_layout()
    return fig


def plot_inner_loop(rounds):
    colors = round_colors(len(rounds))
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))
    for i, (r, c) in enumerate(zip(rounds, colors), start=1):
        if not r["steps"]:
            continue
        it = [s["iter"] for s in r["steps"]]
        ls = "-" if r["feasible"] else "--"
        ax1.semilogy(it, [s["mu"] for s in r["steps"]], ls, color=c, linewidth=2)
        ax2.semilogy(it, [s["pres"] for s in r["steps"]], ls, color=c, linewidth=2)
        # Direct label on the first and last round only.
        if i in (1, len(rounds)):
            ax1.annotate(f"round {i}", (it[-1], r["steps"][-1]["mu"]), xytext=(4, 0),
                         textcoords="offset points", va="center", fontsize=9, color="#474747")

    ax1.set(xlabel="Clarabel step", ylabel="Barrier weight μ (log)",
            title="μ shrinks every step: the barrier wall thins")
    ax2.set(xlabel="Clarabel step", ylabel="Primal residual (log)",
            title="Feasible rounds drive it to ~0; infeasible ones stall")
    legend = [Line2D([], [], color=colors[0], linewidth=2, label="Early round"),
              Line2D([], [], color=colors[-1], linewidth=2, label="Late round"),
              Line2D([], [], color="#474747", linewidth=2, label="Feasible"),
              Line2D([], [], color="#474747", linewidth=2, linestyle="--", label="Infeasible")]
    ax2.legend(handles=legend, loc="upper right", frameon=False)
    for ax in (ax1, ax2):
        style(ax)
    fig.suptitle("Inner loop: Clarabel's interior-point steps in every round")
    fig.tight_layout()
    return fig


def plot_speed_by_round(rounds, base):
    feasible = [(i, r) for i, r in enumerate(rounds, start=1) if r["feasible"]]
    colors = round_colors(len(feasible))
    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(8, 7))
    for (i, r), c in zip(feasible, colors):
        durations = r["alpha"] * base
        t, _, v, a = sample_trajectory(r["coeffs"], durations, points_per_segment=201, normalized=True)
        label = f"round {i}: α = {r['alpha']:.3f}, T = {durations.sum():.1f} s"
        ax1.plot(t / t[-1], np.linalg.norm(v, axis=1), color=c, linewidth=2, label=label)
        ax2.plot(t / t[-1], np.linalg.norm(a, axis=1), color=c, linewidth=2)
    for ax, limit, name in ((ax1, V_MAX, "Speed (m/s)"), (ax2, A_MAX, "|Acceleration| (m/s²)")):
        ax.axhline(limit, color=LIMIT, linestyle="--", linewidth=1.2)
        ax.annotate("limit", (1, limit), xytext=(-2, 4), textcoords="offset points",
                    ha="right", color="#474747", fontsize=9)
        ax.set_ylabel(name)
        style(ax)
    ax1.set_title("Feasible rounds: smaller α → faster → closer to the limits")
    ax1.set_ylim(0, 1.4 * V_MAX)                      # headroom so the legend clears the curves
    ax1.legend(loc="upper center", ncol=2, fontsize=8, frameon=False)
    ax2.set_xlabel("Fraction of total time")
    fig.tight_layout()
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("csv", nargs="?", help="CSV with x,y waypoint columns")
    parser.add_argument("--timing", choices=("trapezoid", "nominal"), default="trapezoid",
                        help="base durations Tbar_i (default: trapezoid, as adaptive_time.py)")
    parser.add_argument("--no-show", action="store_true", help="save figures without opening them")
    args = parser.parse_args()

    waypoints = load_waypoints(args.csv)
    base = (trapezoid_durations(waypoints) if args.timing == "trapezoid"
            else nominal_durations(waypoints, NOMINAL_SPEED))

    model = TimeScaledMinSnap(waypoints, base, limits_at="samples")
    rounds = record_rounds(model)
    alpha, _ = find_smallest_alpha(model)

    print(f"\n{'round':>5} {'alpha':>9} {'result':>10} {'Clarabel steps':>15}  Clarabel status")
    for i, r in enumerate(rounds, start=1):
        print(f"{i:5d} {r['alpha']:9.5f} {'feasible' if r['feasible'] else 'infeasible':>10} "
              f"{len(r['steps']):15d}  {r['clarabel_status']}")
    print(f"\nSmallest feasible alpha {alpha:.5f}: total time {alpha * base.sum():.2f} s, "
          f"{len(rounds)} SOCP solves, {sum(len(r['steps']) for r in rounds)} Clarabel steps")

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    save_figure(plot_outer_loop(rounds, alpha), OUT_DIR, "outer_loop.png")
    save_figure(plot_inner_loop(rounds), OUT_DIR, "inner_loop.png")
    save_figure(plot_speed_by_round(rounds, base), OUT_DIR, "speed_by_round.png")
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
