"""Shortest-time minimum-snap SOCP on the TurtleBot3 house SLAM map.

Uses the Diagonal-A* routes planned on the SLAM map
(turtlebot3_house_slam/nav2/diagonal_astar/<route>.csv) and the SOCP of
adaptive_time.py instead of the QP of minimum_snap_slam.py: true speed and acceleration limits (Euclidean norm, checked
along every segment), and the smallest time scale alpha that satisfies them.

A sample counts as blocked when it is not in known free space on the map.

Run:     python adaptive_time_slam.py [--route B_middle_room] [--v-max 0.2] [--a-max 0.2] [--timing nominal|trapezoid] [--alpha 3.5] [--no-show]
Output:  slam/results/adaptive_time/
"""
import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # trajectory/: common.py, adaptive_time.py

from adaptive_time import plot_motion, print_axis_extremes, print_report, solve_shortest_time
from common import sample_trajectory, save_figure
from minimum_snap_slam import ROUTES, load_map, load_route, plot_map, report_collisions

OUT_DIR = Path(__file__).resolve().parent / "results" / "adaptive_time"   # + "_trapezoid" with --timing trapezoid

V_MAX = 0.5             # m/s,   paper Table 3
A_MAX = 0.2             # m/s^2, paper Table 3


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--route", choices=ROUTES, default=ROUTES[0])
    parser.add_argument("--v-max", type=float, default=V_MAX, help="speed limit (m/s)")
    parser.add_argument("--a-max", type=float, default=A_MAX, help="acceleration limit (m/s^2)")
    parser.add_argument("--alpha", type=float, default=None,
                        help="fixed time scale (default: search for the smallest feasible one)")
    parser.add_argument("--timing", choices=["nominal", "trapezoid"], default="nominal",
                        help="base durations: d / 0.2 m/s (as the QP) or stop at every waypoint")
    parser.add_argument("--no-show", action="store_true", help="save figures without opening them")
    args = parser.parse_args()

    grid, origin, resolution = load_map()
    waypoints = load_route(args.route)
    print(f"Route {args.route}: ", end="")
    alpha, coeffs, durations = solve_shortest_time(waypoints, args.v_max, args.a_max, args.alpha, args.timing)
    print_report(f"SOCP on {args.route}", coeffs, durations, args.v_max, args.a_max)

    times, positions, velocities, accelerations = sample_trajectory(
        coeffs, durations, points_per_segment=101, normalized=True)
    print_axis_extremes(times, accelerations)
    hits = report_collisions(grid, origin, resolution, times, positions)

    global OUT_DIR
    if args.timing == "trapezoid":
        OUT_DIR = OUT_DIR.with_name("adaptive_time_trapezoid")
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    np.savez(OUT_DIR / f"{args.route}_solution.npz", waypoints=waypoints, alpha=alpha,
             durations=durations, coefficients=coeffs)
    save_figure(plot_map(grid, origin, resolution, waypoints, positions, hits, args.route,
                         "SOCP trajectory"),
                OUT_DIR, f"{args.route}_trajectory.png")
    save_figure(plot_motion(times, velocities, accelerations, durations, args.v_max, args.a_max,
                            f"{args.route}: SOCP motion profiles"),
                OUT_DIR, f"{args.route}_motion.png")
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
