"""Minimum-snap QP on the paper's Figure 9 map (Luo et al., Machines 2024, 12, 668).

The paper's A* waypoints are joined by 5th-order polynomials. Each segment is
driven at a constant reference speed, and the limits are checked per axis at
the junctions only, as in the paper.

Run:     python minimum_snap_paper.py [--no-show]
Output:  path/results/minimum_snap_paper/
"""
import argparse
import json
from pathlib import Path

import cvxpy as cp
import matplotlib.pyplot as plt
import numpy as np

import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # trajectory/: common.py, adaptive_time.py

from common import (constant_speed_timing, plot_motion, print_summary,
                    sample_trajectory, save_figure, solve_min_snap)

FIG9_MAP = Path(__file__).resolve().parents[2] / "path_search" / "fig9_map.json"
OUT_DIR = Path(__file__).resolve().parent / "results" / "minimum_snap_paper"

REFERENCE_SPEED = 0.2   # m/s, sets the segment durations
V_MAX = 0.5             # m/s
A_MAX = 0.2             # m/s^2


def load_figure9_case():
    """Occupancy grid (row = y, col = x) and the paper's A* waypoints at cell centres."""
    data = json.loads(FIG9_MAP.read_text())
    grid = np.zeros((10, 10), dtype=int)
    for x, y in data["cells"]:
        grid[y, x] = 1
    waypoints = np.asarray(data["paper_path"], dtype=float) + 0.5
    return grid, waypoints


def samples_in_obstacles(grid, positions):
    """Indices of trajectory samples that fall inside an occupied 1 m cell."""
    cols, rows = np.floor(positions).astype(int).T
    inside = (rows >= 0) & (rows < grid.shape[0]) & (cols >= 0) & (cols < grid.shape[1])
    hit = np.zeros(len(positions), dtype=bool)
    hit[inside] = grid[rows[inside], cols[inside]] == 1
    return np.flatnonzero(hit)


def plot_map(grid, waypoints, positions, hits):
    fig, ax = plt.subplots()
    rows, cols = grid.shape
    ax.imshow(grid, origin="lower", extent=(0, cols, 0, rows),
              cmap="Greys", vmin=0, vmax=1.5, interpolation="nearest")
    ax.plot(*waypoints.T, "o--", color="tab:blue", markersize=4, label="A* waypoints")
    ax.plot(*positions.T, color="tab:red", linewidth=2, label="Minimum-snap trajectory")
    if len(hits):
        ax.scatter(*positions[hits].T, color="orange", marker="x", s=60, zorder=5,
                   label="Samples in occupied cells")
    ax.set(xticks=range(cols + 1), yticks=range(rows + 1), xlabel="x (m)", ylabel="y (m)",
           aspect="equal", title="Paper Figure 9 map")
    ax.grid(alpha=0.2)
    ax.legend()
    fig.tight_layout()
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--no-show", action="store_true", help="save figures without opening them")
    args = parser.parse_args()

    grid, waypoints = load_figure9_case()
    durations = constant_speed_timing(waypoints, REFERENCE_SPEED)
    print(f"{len(waypoints)} waypoints, {len(durations)} segments")

    coeffs, problem = solve_min_snap(waypoints, durations, V_MAX, A_MAX, solver=cp.OSQP,
                                     max_iter=100_000, eps_abs=1e-8, eps_rel=1e-8)
    times, positions, velocities, accelerations = sample_trajectory(coeffs, durations)
    print_summary(problem, times, velocities, accelerations)

    hits = samples_in_obstacles(grid, positions)
    print(f"Samples in occupied cells: {len(hits)} of {len(times)}")
    if len(hits):
        i = hits[0]
        print(f"First hit at t = {times[i]:.4f} s, position {positions[i]} m")

    save_figure(plot_map(grid, waypoints, positions, hits), OUT_DIR, "trajectory.png")
    save_figure(plot_motion(times, velocities, accelerations, V_MAX, A_MAX,
                            "Figure 9 map: motion profiles"), OUT_DIR, "motion.png")
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
