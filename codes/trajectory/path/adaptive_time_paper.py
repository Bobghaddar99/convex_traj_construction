"""Shortest-time minimum-snap SOCP on the paper's Figure 9 map.

Same A* waypoints as minimum_snap_paper.py, but solved with the SOCP of
adaptive_time.py: true speed and acceleration limits (Euclidean norm, checked
along every segment) and the smallest time scale alpha that satisfies them.

Run:     python adaptive_time_paper.py [--v-max 0.5] [--a-max 0.2] [--timing nominal|trapezoid] [--alpha 3] [--no-show]
Output:  path/results/adaptive_time/
"""
import argparse
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # trajectory/: common.py, adaptive_time.py

from adaptive_time import plot_motion, print_axis_extremes, print_report, solve_shortest_time
from common import sample_trajectory, save_figure
from minimum_snap_paper import load_figure9_case, plot_map, samples_in_obstacles

OUT_DIR = Path(__file__).resolve().parent / "results" / "adaptive_time"   # + "_trapezoid" with --timing trapezoid

V_MAX = 0.5             # m/s,   paper Table 3
A_MAX = 0.2             # m/s^2, paper Table 3


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--v-max", type=float, default=V_MAX, help="speed limit (m/s)")
    parser.add_argument("--a-max", type=float, default=A_MAX, help="acceleration limit (m/s^2)")
    parser.add_argument("--alpha", type=float, default=None,
                        help="fixed time scale (default: search for the smallest feasible one)")
    parser.add_argument("--timing", choices=["nominal", "trapezoid"], default="nominal",
                        help="base durations: d / 0.2 m/s (as the QP) or stop at every waypoint")
    parser.add_argument("--no-show", action="store_true", help="save figures without opening them")
    args = parser.parse_args()

    grid, waypoints = load_figure9_case()
    print("Paper Figure 9 path: ", end="")
    alpha, coeffs, durations = solve_shortest_time(waypoints, args.v_max, args.a_max, args.alpha, args.timing)
    print_report("SOCP on the Figure 9 path", coeffs, durations, args.v_max, args.a_max)

    times, positions, velocities, accelerations = sample_trajectory(
        coeffs, durations, points_per_segment=101, normalized=True)
    print_axis_extremes(times, accelerations)
    hits = samples_in_obstacles(grid, positions)
    print(f"\nSamples in occupied cells: {len(hits)} of {len(times)}")
    if len(hits):
        i = hits[0]
        print(f"First hit at t = {times[i]:.4f} s, position {positions[i]} m")

    global OUT_DIR
    if args.timing == "trapezoid":
        OUT_DIR = OUT_DIR.with_name("adaptive_time_trapezoid")
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    np.savez(OUT_DIR / "figure9_solution.npz", waypoints=waypoints, alpha=alpha,
             durations=durations, coefficients=coeffs)
    save_figure(plot_map(grid, waypoints, positions, hits), OUT_DIR, "figure9_trajectory.png")
    save_figure(plot_motion(times, velocities, accelerations, durations, args.v_max, args.a_max,
                            "Figure 9 path: SOCP motion profiles"),
                OUT_DIR, "figure9_motion.png")
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
