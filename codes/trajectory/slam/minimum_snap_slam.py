"""The paper's minimum-snap QP on the TurtleBot3 house SLAM map.

Uses the Diagonal-A* routes planned on the SLAM map
(turtlebot3_house_slam/nav2/diagonal_astar/<route>.csv). Each segment is
driven at a constant reference speed, and the limits are checked per axis at
the junctions only, as in the paper. adaptive_time_slam.py solves the same
routes with the SOCP instead.

A sample counts as blocked when it is not in known free space on the map.

Run:     python minimum_snap_slam.py [--route B_middle_room] [--no-show]
Output:  slam/results/minimum_snap_slam/
"""
import argparse
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # trajectory/: common.py

from common import (constant_speed_timing, plot_motion, print_summary, sample_trajectory,
                    save_figure, solve_min_snap)

HOUSE = Path(__file__).resolve().parents[2] / "turtlebot3_house_slam"
MAP_YAML = HOUSE / "maps" / "turtlebot3_house.yaml"
ROUTES_DIR = HOUSE / "nav2" / "diagonal_astar"
ROUTES = ["A_south_west_room", "B_middle_room", "C_south_east_room"]
OUT_DIR = Path(__file__).resolve().parent / "results" / "minimum_snap_slam"

REFERENCE_SPEED = 0.2   # m/s, sets the segment durations
V_MAX = 0.5             # m/s,   paper Table 3
A_MAX = 0.2             # m/s^2, paper Table 3
FREE_PIXEL = 240        # same "known free" threshold as the house A* planner


# --------------------------------------------------------------------------- house map
def load_map():
    """Grey-level map (row 0 = bottom), origin (x, y) in metres and resolution in m/pixel."""
    meta = yaml.safe_load(MAP_YAML.read_text())
    with Image.open(MAP_YAML.with_name(meta["image"])) as image:
        grid = np.flipud(np.array(image.convert("L")))
    return grid, np.array(meta["origin"][:2]), meta["resolution"]


def load_route(route):
    return np.loadtxt(ROUTES_DIR / f"{route}.csv", delimiter=",", skiprows=1)


def samples_not_free(grid, origin, resolution, positions):
    """Indices of samples outside known free space (or off the map)."""
    cols, rows = np.floor((positions - origin) / resolution).astype(int).T
    inside = (rows >= 0) & (rows < grid.shape[0]) & (cols >= 0) & (cols < grid.shape[1])
    free = np.zeros(len(positions), dtype=bool)
    free[inside] = grid[rows[inside], cols[inside]] > FREE_PIXEL
    return np.flatnonzero(~free)


def plot_map(grid, origin, resolution, waypoints, positions, hits, route, label):
    fig, ax = plt.subplots()
    rows, cols = grid.shape
    x0, y0 = origin
    extent = (x0, x0 + cols * resolution, y0, y0 + rows * resolution)
    ax.imshow(grid, origin="lower", extent=extent, cmap="gray", vmin=0, vmax=255,
              interpolation="nearest")
    ax.plot(*waypoints.T, "o--", color="tab:blue", markersize=3, label="A* waypoints")
    ax.plot(*positions.T, color="tab:red", label=label)
    if len(hits):
        ax.scatter(*positions[hits].T, marker="x", color="orange", label="Blocked samples")
    ax.set(xlabel="Map x (m)", ylabel="Map y (m)", aspect="equal", title=route)
    ax.legend()
    fig.tight_layout()
    return fig


def report_collisions(grid, origin, resolution, times, positions):
    hits = samples_not_free(grid, origin, resolution, positions)
    print(f"\nSamples outside known free space: {len(hits)} of {len(times)}")
    if len(hits):
        i = hits[0]
        print(f"First hit at t = {times[i]:.4f} s, position {positions[i]} m")
    return hits


# --------------------------------------------------------------------------- main
def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--route", choices=ROUTES, default=ROUTES[0])
    parser.add_argument("--no-show", action="store_true", help="save figures without opening them")
    args = parser.parse_args()

    grid, origin, resolution = load_map()
    waypoints = load_route(args.route)
    durations = constant_speed_timing(waypoints, REFERENCE_SPEED)
    print(f"Route {args.route}: {len(waypoints)} waypoints, {len(durations)} segments")

    coeffs, problem = solve_min_snap(waypoints, durations, V_MAX, A_MAX)
    times, positions, velocities, accelerations = sample_trajectory(coeffs, durations)
    print_summary(problem, times, velocities, accelerations)
    hits = report_collisions(grid, origin, resolution, times, positions)

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    np.savez(OUT_DIR / f"{args.route}_solution.npz", waypoints=waypoints,
             durations=durations, coefficients=coeffs)
    save_figure(plot_map(grid, origin, resolution, waypoints, positions, hits, args.route,
                         "Minimum-snap QP trajectory"),
                OUT_DIR, f"{args.route}_trajectory.png")
    save_figure(plot_motion(times, velocities, accelerations, V_MAX, A_MAX,
                            f"{args.route}: QP motion profiles"),
                OUT_DIR, f"{args.route}_motion.png")
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
