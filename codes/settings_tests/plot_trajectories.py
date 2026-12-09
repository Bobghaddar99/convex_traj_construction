"""Trajectory pictures of the four settings tests, on top of each other. Reads only the saved results.

For each part (path_socp, house_socp, path_qp, house_qp) and the chosen planners, one row per case:
    map        the trajectory of every test (zoomed on the path)
    |v|, |a|   against time, limits dashed
    title      total time of each test and the largest position difference from 1_default
               (at the same fraction of the trajectory time), so even invisible differences have a number

Run (after run_tests.py):
    python plot_trajectories.py                         # Diagonal A* and RRT*
    python plot_trajectories.py --methods diagonal dijkstra rrt
Output here: trajectories_<part>.png
"""
import argparse
import glob
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
CODES = os.path.dirname(HERE)
TESTS = ["1_default", "2_qp_clarabel", "3_socp_strict", "4_loose_fast"]
COLORS = {"1_default": "#257de0", "2_qp_clarabel": "#f47230", "3_socp_strict": "#00b894", "4_loose_fast": "#f2a600"}
STYLES = {"1_default": "-", "2_qp_clarabel": "--", "3_socp_strict": "-.", "4_loose_fast": ":"}
NAMES = {"dijkstra": "Dijkstra", "euclidean": "Euclidean A*", "manhattan": "Manhattan A*",
         "diagonal": "Diagonal A*", "rrt": "RRT*"}
V_LIM, A_LIM, RED = 0.5, 0.2, "#d03b3b"


def trajectory(test, part, method, goal):
    if part.startswith("path"):
        f = os.path.join(HERE, test, part, f"grid_map_1_{method}_trajectory.csv")
    else:
        f = os.path.join(HERE, test, part, method, f"{goal}_trajectory.csv")
    if not os.path.exists(f):
        return None
    d = np.loadtxt(f, delimiter=",", skiprows=1, ndmin=2)
    return dict(t=d[:, 0], pos=d[:, 1:3], speed=np.hypot(d[:, 3], d[:, 4]), acc=np.hypot(d[:, 5], d[:, 6]))


def max_difference(a, b):
    """Largest distance between two trajectories at the same fraction of their own total time."""
    s = np.linspace(0, 1, 2000)
    pa = np.column_stack([np.interp(s, a["t"] / a["t"][-1], a["pos"][:, k]) for k in (0, 1)])
    pb = np.column_stack([np.interp(s, b["t"] / b["t"][-1], b["pos"][:, k]) for k in (0, 1)])
    return float(np.hypot(*(pa - pb).T).max())


def draw_background(ax, part):
    if part.startswith("path"):
        occ = np.flipud(np.loadtxt(os.path.join(CODES, "path_search", "results", "grid_map_1.txt"), dtype=int))
        for cy, cx in zip(*np.nonzero(occ)):
            ax.add_patch(Rectangle((cx + .04, cy + .04), .92, .92, color="#1baf7a", alpha=.45, lw=0))
    else:
        yml = os.path.join(CODES, "turtlebot3_house_slam", "maps", "turtlebot3_house.yaml")
        m = yaml.safe_load(open(yml))
        img = np.array(Image.open(os.path.join(os.path.dirname(yml), m["image"])))
        ox, oy, r = m["origin"][0], m["origin"][1], m["resolution"]
        ax.imshow(img, cmap="gray", vmin=0, vmax=255, interpolation="nearest",
                  extent=[ox, ox + img.shape[1] * r, oy, oy + img.shape[0] * r])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--methods", nargs="+", default=["diagonal", "rrt"], choices=list(NAMES))
    ap.add_argument("--parts", nargs="+", default=["path_socp", "house_socp", "path_qp", "house_qp"])
    a = ap.parse_args()
    goals = sorted({os.path.basename(f)[:-len("_trajectory.csv")]
                    for f in glob.glob(os.path.join(HERE, TESTS[0], "house_socp", "*", "*_trajectory.csv"))})

    for part in a.parts:
        cases = [(m, g) for m in a.methods for g in (["grid_map_1"] if part.startswith("path") else goals)]
        fig, axes = plt.subplots(len(cases), 3, figsize=(17, 3.4 * len(cases) + 1.2), squeeze=False,
                                 gridspec_kw=dict(width_ratios=[1, 1.4, 1.4]))
        for row, (method, goal) in zip(axes, cases):
            trs = {t: trajectory(t, part, method, goal) for t in TESTS}
            trs = {t: v for t, v in trs.items() if v is not None}
            if not trs:
                for ax in row:
                    ax.axis("off")
                continue
            ax_map, ax_v, ax_a = row
            draw_background(ax_map, part)
            for t, tr in trs.items():
                kw = dict(c=COLORS[t], ls=STYLES[t], lw=1.6)
                ax_map.plot(*tr["pos"].T, **kw)
                ax_v.plot(tr["t"], tr["speed"], **kw)
                ax_a.plot(tr["t"], tr["acc"], **kw)
            pts = np.vstack([tr["pos"] for tr in trs.values()])
            lo, hi = pts.min(axis=0) - .6, pts.max(axis=0) + .6
            ax_map.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), aspect="equal")
            ax_map.tick_params(labelsize=7)
            base = trs.get("1_default")
            info = []
            for t, tr in trs.items():
                d = "" if base is None or t == "1_default" else f", Δ {100 * max_difference(base, tr):.1f} cm"
                info.append(f"{t.split('_', 1)[0]}: {tr['t'][-1]:.1f} s{d}")
            ax_map.set_title(f"{NAMES[method]}" + ("" if part.startswith("path") else f", {goal.split('_')[0]}"),
                             fontsize=9)
            ax_v.set_title("  |  ".join(info), fontsize=7.5, loc="left")
            for ax, lim, lab in ((ax_v, V_LIM, "|v| (m/s)"), (ax_a, A_LIM, "|a| (m/s²)")):
                ax.axhline(lim, c=RED, ls="--", lw=1.2)
                ax.set_ylabel(lab, fontsize=8)
                ax.grid(color="#e1e0d9", lw=.5)
                ax.set_axisbelow(True)
                ax.spines[["top", "right"]].set_visible(False)
                ax.tick_params(labelsize=7)
            peaks = [tr["acc"].max() for tr in trs.values()]
            if part.endswith("socp"):          # zoom on the limit, where the tests differ
                ax_a.set_ylim(0, max(peaks) * 1.08)
            ax_a.set_title("peak |a|: " + "  ".join(f"{t.split('_', 1)[0]}: {tr['acc'].max():.4f}"
                                                    for t, tr in trs.items()), fontsize=7.5, loc="left")
        for ax in axes[-1][1:]:
            ax.set_xlabel("time (s)")
        handles = [Line2D([], [], c=COLORS[t], ls=STYLES[t], lw=2, label=t) for t in TESTS] + \
                  [Line2D([], [], c=RED, ls="--", lw=1.2, label="limit")]
        fig.legend(handles=handles, loc="lower center", ncol=5, frameon=False, fontsize=9)
        fig.suptitle(f"{part}: trajectories of the four settings tests on top of each other "
                     "(Δ = largest position difference from 1_default)", fontsize=11)
        fig.tight_layout(rect=(0, .03, 1, .97))
        out = os.path.join(HERE, f"trajectories_{part}.png")
        fig.savefig(out, dpi=120)
        plt.close(fig)
        print("written", out)


if __name__ == "__main__":
    main()
