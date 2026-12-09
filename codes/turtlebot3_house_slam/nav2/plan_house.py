"""Waypoints on the house SLAM map from all five planners, for the QP, the SOCP and Nav2's DWA.

From the spawn point (0, 0) to each goal of nav2/goals.json, on a SLAM map (maps/turtlebot3_house.yaml
by default, or a new one from launch.sh, e.g. runs/my_map/map_005.yaml). Only the map is read.

Grid searches (Dijkstra, Euclidean A*, Manhattan A*, Diagonal A*): path_search/replicate_5_1.py's,
    on the grid of plan_diagonal_astar.py: 0.2 m cells; a cell can be used if its centre region is at
    least 0.3 m from anything that is not free in the SLAM map (0.12 m robot radius plus margin;
    unknown counts as blocked); 8-connected, no corner cutting, p = 0.001.
    Waypoints: the spawn point, the centres of the path cells, the exact goal (as plan_diagonal_astar.py,
    whose Diagonal A* files this reproduces exactly).
RRT*: trajectory/path/rrt_star_planner.py, as trajectory/slam/rrt_star_slam.py: in continuous space,
    keeping 0.3 m from every pixel that is not free, then shortcut and resampled to segments <= 1 m.
    RRT* is random: --rrt-seed fixes it.

Run with the Python that has `pathfinding` (conda):
    python plan_house.py
    python plan_house.py --map ../runs/my_map/map_005.yaml
    python plan_house.py --goal-set tuning
Output, in nav2/plans/<map name>/ (or --out):
    <method>/<goal>.csv   x,y waypoints in metres (the format run_goals.py reads through PLAN_DIR)
    search.csv            per goal and method: path length, waypoints, nodes, planning time, clearance
    paths.png             one panel per goal, the five paths on the map
"""
import argparse
import csv
import json
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.dirname(HERE)                       # turtlebot3_house_slam
CODES = os.path.dirname(ROOT)
TRAJ = os.path.join(CODES, "trajectory")      # or trajectory_core/ if trajectory/ was trimmed
sys.path[:0] = [os.path.join(CODES, "path_search"),
                os.path.join(TRAJ, "path") if os.path.isdir(TRAJ) else os.path.join(CODES, "trajectory_core")]
from pathfinding.core.diagonal_movement import DiagonalMovement  # noqa: E402
from replicate_5_1 import algorithms, path_length, run           # noqa: E402
import rrt_star_planner as rrt                                    # noqa: E402

FREE_PIXEL = 240          # "known free" in the SLAM image, as plan_diagonal_astar.py and rrt_star_slam.py
START = (0.0, 0.0)        # the spawn point in the map frame
# short name -> (planner name, fixed colour), the same as path_search/dwa_any_map.py
METHODS = {"dijkstra": ("Dijkstra (Reference)", "#257de0"), "euclidean": ("Euclidean Distance", "#f47230"),
           "manhattan": ("Manhattan Distance", "#00b894"), "diagonal": ("Diagonal Distance", "#f2a600"),
           "rrt": ("RRT*", "#ee7fac")}


def load_map(yaml_path):
    meta = yaml.safe_load(open(yaml_path))
    image = np.array(Image.open(os.path.join(os.path.dirname(yaml_path), meta["image"])))
    return image, meta["resolution"], tuple(meta["origin"][:2])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", default=os.path.join(ROOT, "maps", "turtlebot3_house.yaml"), help="SLAM map .yaml")
    ap.add_argument("--goals", default=os.path.join(HERE, "goals.json"))
    ap.add_argument("--goal-set", default="test", help="which goals in goals.json (test or tuning)")
    ap.add_argument("--algorithms", nargs="+", choices=list(METHODS), default=list(METHODS))
    ap.add_argument("--cell", type=float, default=0.2, help="grid cell of the searches (m)")
    ap.add_argument("--clearance", type=float, default=0.3, help="distance kept from anything not free (m)")
    ap.add_argument("--p", type=float, default=0.001, help="tie-breaking coefficient of Eq. (9)")
    ap.add_argument("--repeats", type=int, default=15, help="timing repetitions per search (median reported)")
    ap.add_argument("--rrt-seed", type=int, default=0)
    ap.add_argument("--rrt-iters", type=int, default=6000)
    ap.add_argument("--max-seg", type=float, default=1.0, help="RRT* waypoints: segments at most this long (m)")
    ap.add_argument("--out", help="output folder (default nav2/plans/<map name>)")
    a = ap.parse_args()

    image, res, (ox, oy) = load_map(a.map)
    free_px = np.flipud(image) > FREE_PIXEL                       # row 0 = lowest y
    dist = ndimage.distance_transform_edt(free_px) * res          # distance to the nearest non-free pixel

    # --- the grid of plan_diagonal_astar.py
    k = round(a.cell / res)
    h, w = dist.shape[0] // k, dist.shape[1] // k
    Y, X = np.indices((h, w))
    centre = np.minimum.reduce([dist[Y * k + i, X * k + j] for i in (1, 2) for j in (1, 2)])
    occ = (centre < a.clearance).astype(int)
    cell = lambda x, y: (int((x - ox) / a.cell), int((y - oy) / a.cell))
    world = lambda c: (ox + (c[0] + .5) * a.cell, oy + (c[1] + .5) * a.cell)
    finders = algorithms(DiagonalMovement.only_when_no_obstacle, a.p)

    # --- the free-space test of rrt_star_slam.py
    def clearance(points):
        p = np.atleast_2d(points)
        cols, rows = np.floor((p - (ox, oy)) / res).astype(int).T
        inside = (rows >= 0) & (rows < dist.shape[0]) & (cols >= 0) & (cols < dist.shape[1])
        out = np.zeros(len(p))
        out[inside] = dist[rows[inside], cols[inside]]
        return out
    free = lambda points, margin: clearance(points) > margin
    bounds = (np.array([ox, oy]), np.array([ox, oy]) + np.array(dist.shape[::-1]) * res)

    goals = json.load(open(a.goals))[a.goal_set]
    name = os.path.splitext(os.path.basename(a.map))[0]
    out = a.out or os.path.join(HERE, "plans", name)
    print(f"map {a.map}: {image.shape[1]} x {image.shape[0]} px at {res} m; grid {w} x {h} cells of {a.cell} m; "
          f"clearance {a.clearance} m; goals: {', '.join(goals)}\n")

    rows = []
    paths = {}
    for gname, g in goals.items():
        goal = (g["x"], g["y"])
        for short in a.algorithms:
            label = METHODS[short][0]
            if short == "rrt":
                raw, tree, _, t = rrt.rrt_star(np.random.default_rng(a.rrt_seed), a.clearance, a.rrt_iters,
                                               start=np.array(START), goal=np.array(goal), bounds=bounds, free=free)
                if raw is None:
                    print(f"{gname:<20} {label:<22} no path in {a.rrt_iters} iterations (try --rrt-iters/--rrt-seed)")
                    continue
                wp = rrt.resample(rrt.shortcut(raw, a.clearance, free=free), a.max_seg)
                length, nodes = float(np.linalg.norm(np.diff(wp, axis=0), axis=1).sum()), len(tree)
                fmt = "%.4f"
            else:
                path, nodes, _ = run(finders[label](), occ, cell(*START), cell(*goal))
                if not path:
                    print(f"{gname:<20} {label:<22} no path (is the start or goal blocked on this map?)")
                    continue
                t = float(np.median([run(finders[label](), occ, cell(*START), cell(*goal))[2]
                                     for _ in range(a.repeats)]))
                wp = np.array([START] + [world(c) for c in path[1:-1]] + [goal])
                length, fmt = path_length(path, a.cell), "%.3f"
            os.makedirs(os.path.join(out, short), exist_ok=True)
            np.savetxt(os.path.join(out, short, gname + ".csv"), wp, delimiter=",", header="x,y", comments="", fmt=fmt)
            # smallest distance to anything not free along the straight segments between waypoints
            seg = np.vstack([a_ + np.linspace(0, 1, 40)[:, None] * (b_ - a_) for a_, b_ in zip(wp[:-1], wp[1:])])
            rows.append(dict(goal=gname, method=label, path_length_m=round(length, 4), waypoints=len(wp),
                             nodes=nodes, planning_time_s=f"{t:.6f}",
                             min_clearance_m=round(float(clearance(seg).min()), 3)))
            paths[gname, short] = wp
            print(f"{gname:<20} {label:<22} {length:6.2f} m  {len(wp):3d} waypoints  {nodes:5d} nodes  "
                  f"{1e3 * t:8.2f} ms  clearance {rows[-1]['min_clearance_m']:.2f} m")
        print()

    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "search.csv"), "w", newline="") as f:
        wr = csv.DictWriter(f, rows[0].keys())
        wr.writeheader()
        wr.writerows(rows)

    extent = [ox, ox + image.shape[1] * res, oy, oy + image.shape[0] * res]
    fig, axes = plt.subplots(1, len(goals), figsize=(6.5 * len(goals), 6.2), squeeze=False)
    for ax, (gname, g) in zip(axes[0], goals.items()):
        ax.imshow(image, cmap="gray", vmin=0, vmax=255, extent=extent, interpolation="nearest")
        drawn = [paths[gname, s] for s in a.algorithms if (gname, s) in paths]
        for short in a.algorithms:
            if (gname, short) in paths:
                wp = paths[gname, short]
                ax.plot(*wp.T, "o", ms=4, mfc="none", mew=1.3, c=METHODS[short][1],   # waypoints only
                        label=f"{METHODS[short][0]} ({len(wp)} waypoints)")
        ax.plot(*START, "*", c="#2a78d6", ms=16, mec="k")
        ax.plot(g["x"], g["y"], "*", c="k", ms=16)
        if drawn:
            pts = np.vstack(drawn)
            lo, hi = pts.min(axis=0) - 1, pts.max(axis=0) + 1
            ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]))
        ax.set_aspect("equal")
        ax.set_title(gname.replace("_", " "), fontsize=11)
        ax.legend(loc="best", fontsize=7, framealpha=0.85)       # counts differ per goal: one legend per panel
        ax.set_xlabel("map x (m)")
    axes[0][0].set_ylabel("map y (m)")
    fig.suptitle(f"Waypoints (markers only) from five planners on the SLAM map {name} "
                 f"(grid {a.cell} m, clearance {a.clearance} m)", fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(os.path.join(out, "paths.png"), dpi=130)
    plt.close(fig)
    print("written to", out)


if __name__ == "__main__":
    main()
