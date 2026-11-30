"""Figures for rrt_star_qp.py. Every function saves its PNGs into the folder `out`."""
import shutil
import subprocess

import matplotlib.pyplot as plt
import numpy as np

import rrt_star_planner as planner

BLUE, RED = "tab:blue", "tab:red"


def save(fig, out, name):
    fig.tight_layout()
    fig.savefig(out / name, dpi=150)
    plt.close(fig)


def draw_map(ax):
    """Obstacle cells (faint), obstacle discs, start and goal stars."""
    for cx, cy in planner.OBSTACLES:
        ax.add_patch(plt.Rectangle((cx - 0.5, cy - 0.5), 1, 1, color="#1aa58a", alpha=0.08, lw=0))
        ax.add_patch(plt.Circle((cx, cy), planner.OBS_RADIUS, color="#1aa58a"))
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 10)
    ax.set_aspect("equal")
    ax.set_xticks(range(11))
    ax.set_yticks(range(11))
    ax.grid(True, alpha=0.3)
    ax.scatter(*planner.START, s=250, marker="*", facecolors="none", edgecolors=BLUE, zorder=6)
    ax.scatter(*planner.GOAL, s=250, marker="*", facecolors="none", edgecolors=RED, zorder=6)


def plot_xy_components(ax, t, data, quantity, limit=None):
    """x component solid blue, y component dashed red, optional +-limit lines."""
    ax.plot(t, data[:, 0], c=BLUE, label=f"{quantity} x")
    ax.plot(t, data[:, 1], "--", c=RED, label=f"{quantity} y")
    if limit is not None:
        for sign in (-1, 1):
            ax.axhline(sign * limit, c="gray", ls=":", lw=1)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7, loc="upper right")


# --------------------------------------------------------------------------- A* vs RRT*
def plot_comparison(out, a_wp, a_traj, best, rows, v_max):
    """rrt_tree.png, astar_vs_rrt_trajectory.png, speed_profiles.png, seed_statistics.png"""
    r_wp, r_traj = best["wp"], best["traj"]

    # 1. RRT* tree, raw path and waypoints after the shortcut.
    fig, ax = plt.subplots(figsize=(6.5, 6.5))
    draw_map(ax)
    nodes = np.array(best["nodes"])
    for i, p in enumerate(best["parent"]):
        if p >= 0:
            ax.plot(*nodes[[i, p]].T, c="0.75", lw=0.4)
    ax.plot(*best["raw"].T, c="tab:orange", lw=1.2, label="RRT* path")
    ax.plot(*r_wp.T, "o--", c="tab:purple", ms=5, lw=1, label="waypoints after shortcut")
    ax.legend(loc="lower right", fontsize=8)
    ax.set_title(f"RRT* tree ({len(nodes)} nodes) on the paper's Fig. 9 map")
    save(fig, out, "rrt_tree.png")

    # 2. Both trajectories on the map; black dots are samples inside an obstacle.
    fig, ax = plt.subplots(figsize=(6.5, 6.5))
    draw_map(ax)
    for wp, traj, color, label in ((a_wp, a_traj, BLUE, "A* (paper) + min-snap QP"),
                                   (r_wp, r_traj, RED, "RRT* + min-snap QP")):
        _, pos, _, _, _ = traj.sample()
        hit = planner.inside_obstacle(pos)
        ax.plot(*pos.T, c=color, lw=2.2, label=label)
        ax.scatter(*wp[1:-1].T, s=28, facecolors="none", edgecolors=color, zorder=5)
        if hit.any():
            ax.scatter(*pos[hit].T, s=6, c="k", zorder=6)
    ax.scatter([], [], s=6, c="k", label="inside an obstacle")
    ax.legend(loc="lower right", fontsize=8)
    ax.set_title("Same map, same QP: paper's A* waypoints vs RRT* waypoints")
    save(fig, out, "astar_vs_rrt_trajectory.png")

    # 3. Speed along both trajectories.
    fig, ax = plt.subplots(figsize=(8, 3.6))
    for traj, color, label in ((a_traj, BLUE, "A* + QP"), (r_traj, RED, "RRT* + QP")):
        t, _, vel, _, _ = traj.sample()
        ax.plot(t, np.hypot(vel[:, 0], vel[:, 1]), c=color, label=label)
    ax.axhline(v_max, c="gray", ls=":", lw=1, label=f"{v_max} m/s")
    ax.set(xlabel="time (s)", ylabel="speed v (m/s)", title="Robot speed along the trajectory")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    save(fig, out, "speed_profiles.png")

    # 4. Spread over the RRT* seeds, with A* as a reference line.
    rrt_rows = [r for r in rows if r["method"] == "RRT* + QP"]
    a_row = next(r for r in rows if r["method"] == "A* + QP")
    keys = [("polyline_length", "path length (m)"), ("total_time", "total time (s)"),
            ("snap_cost", "snap cost J"), ("time_in_obstacles", "time in obstacles (s)")]
    jitter = np.random.default_rng(0)
    fig, axs = plt.subplots(1, 4, figsize=(12, 3.4))
    for ax, (key, label) in zip(axs, keys):
        values = [r[key] for r in rrt_rows]
        ax.boxplot(values, widths=0.5)
        ax.scatter(1 + jitter.uniform(-0.08, 0.08, len(values)), values,
                   s=10, c=RED, alpha=0.6, label="RRT* seeds")
        ax.axhline(a_row[key], c=BLUE, ls="--", label="A* (paper)")
        ax.set_title(label, fontsize=9)
        ax.set_xticks([])
    axs[0].legend(fontsize=7)
    fig.suptitle(f"RRT* + QP over {len(rrt_rows)} random seeds vs the paper's A* + QP", fontsize=10)
    save(fig, out, "seed_statistics.png")


def plot_acceleration(out, a_traj, r_traj, a_max):
    """acceleration.png: x and y acceleration of both methods (paper Fig. 10 style)."""
    fig, axs = plt.subplots(2, 1, figsize=(8, 5.6), sharex=True, sharey=True)
    for ax, traj, title in ((axs[0], a_traj, "A* waypoints (paper method) + min-snap QP"),
                            (axs[1], r_traj, "RRT* waypoints + min-snap QP")):
        t, _, _, acc, _ = traj.sample()
        plot_xy_components(ax, t, acc, "acceleration", a_max)
        for x in np.cumsum(traj.durations)[:-1]:
            ax.axvline(x, c="gray", lw=0.4, alpha=0.35)
        ax.set_ylim(-0.25, 0.25)
        ax.set_ylabel("acceleration (m/s$^2$)")
        ax.set_title(title, fontsize=10)
    axs[1].set_xlabel("time (s)")
    axs[1].set_xlim(0, 70)
    fig.suptitle(f"Robot accelerations in x and y   (dotted: $\\pm${a_max} m/s$^2$ limit, "
                 "thin lines: junctions)", fontsize=10)
    save(fig, out, "acceleration.png")


def plot_velocity_acceleration(out, a_traj, r_traj, v_max, a_max):
    """velocity_acceleration.png: 2 x 2 grid, one column per method."""
    fig, axs = plt.subplots(2, 2, figsize=(12, 6), sharex=True)
    for col, traj, name in ((0, a_traj, "A* + QP (paper method)"), (1, r_traj, "RRT* + QP")):
        t, _, vel, acc, _ = traj.sample()
        plot_xy_components(axs[0, col], t, vel, "velocity", v_max)
        plot_xy_components(axs[1, col], t, acc, "acceleration", a_max)
        axs[0, col].set(title=name, ylabel="velocity (m/s)", ylim=(-0.2, 0.6))
        axs[1, col].set(xlabel="time (s)", ylabel="acceleration (m/s$^2$)",
                        ylim=(-0.2, 0.2), xlim=(0, 70))
    save(fig, out, "velocity_acceleration.png")


# --------------------------------------------------------------------------- paper Fig. 10
# Values read off the paper's Fig. 10 by eye (approximate).
PAPER_FIG10 = dict(total_time="about 65", vx_max="about 0.40 (t about 61 s)",
                   vx_min="about -0.10 (t about 12 s)", vy_max="about 0.27 (t about 7 s)",
                   ax_max="about 0.11 (t about 59 s)", ax_min="about -0.15 (t about 63 s)",
                   ay_range="about -0.04 to 0.07")


def paper_fig10_image(pdf, out):
    """Crop Fig. 10 (page 15) out of the paper PDF with pdftoppm; None if not possible."""
    if not pdf or not pdf.exists() or shutil.which("pdftoppm") is None:
        return None
    stem = out / "_page15"
    subprocess.run(["pdftoppm", "-f", "15", "-l", "15", "-r", "150", "-png", "-singlefile",
                    str(pdf), str(stem)], check=True, capture_output=True)
    png = stem.with_suffix(".png")
    img = plt.imread(png)
    png.unlink()
    h, w = img.shape[:2]
    return img[int(0.450 * h):int(0.790 * h), int(0.270 * w):int(0.867 * w)]


def plot_paper_comparison(out, pdf, versions):
    """paper_fig10_vs_ours.png: the paper's Fig. 10 (if the PDF is found) next to ours."""
    img = paper_fig10_image(pdf, out)
    ncol = len(versions) + (img is not None)
    fig = plt.figure(figsize=(6 * ncol, 6.4))
    grid = fig.add_gridspec(2, ncol)
    first = 0
    if img is not None:
        ax = fig.add_subplot(grid[:, 0])
        ax.imshow(img)
        ax.axis("off")
        ax.set_title("Paper, Fig. 10 (Luo et al., 2024)", fontsize=11)
        first = 1
    for k, (label, traj) in enumerate(versions):
        t, _, vel, acc, _ = traj.sample()
        top = fig.add_subplot(grid[0, first + k])
        bottom = fig.add_subplot(grid[1, first + k])
        plot_xy_components(top, t, vel, "velocity")
        plot_xy_components(bottom, t, acc, "acceleration")
        top.set(title=label, ylabel="velocity (m/s)", xlim=(0, 70), ylim=(-0.2, 0.6))
        bottom.set(xlabel="time (s)", ylabel="acceleration (m/s$^2$)", xlim=(0, 70), ylim=(-0.2, 0.2))
    save(fig, out, "paper_fig10_vs_ours.png")


def print_fig10_comparison(traj, label):
    t, _, vel, acc, _ = traj.sample(per_seg=400)

    def at(values, pick):
        i = pick(values)
        return f"{values[i]:.3f} (t {t[i]:.1f} s)"

    rows = [("total time", f"{traj.durations.sum():.1f} s", PAPER_FIG10["total_time"] + " s"),
            ("vx max", at(vel[:, 0], np.argmax), PAPER_FIG10["vx_max"]),
            ("vx min", at(vel[:, 0], np.argmin), PAPER_FIG10["vx_min"]),
            ("vy max", at(vel[:, 1], np.argmax), PAPER_FIG10["vy_max"]),
            ("ax max", at(acc[:, 0], np.argmax), PAPER_FIG10["ax_max"]),
            ("ax min", at(acc[:, 0], np.argmin), PAPER_FIG10["ax_min"]),
            ("ay range", f"{acc[:, 1].min():.3f} to {acc[:, 1].max():.3f}", PAPER_FIG10["ay_range"])]
    print(f"\nComparison with the paper's Fig. 10 ({label}):")
    print(f"  {'quantity':<12}{'ours':>26}   paper (read off the figure)")
    for quantity, ours, paper in rows:
        print(f"  {quantity:<12}{ours:>26}   {paper}")


# --------------------------------------------------------------------------- RRT* only
def plot_rrt_only(out, r_wp, r_traj, row, v_max, a_max):
    """rrt_trajectory.png, rrt_velocity_acceleration.png, rrt_acceleration.png"""
    t, pos, vel, acc, _ = r_traj.sample(per_seg=400)

    fig, ax = plt.subplots(figsize=(6.5, 6.5))
    draw_map(ax)
    ax.plot(*r_wp.T, "k--", lw=0.8, alpha=0.5, label="RRT* waypoints (polyline)")
    ax.plot(*pos.T, c="#3cb043", lw=2.8, label="RRT* + min-snap QP trajectory")
    ax.scatter(*r_wp[1:-1].T, s=40, facecolors="none", edgecolors="k", zorder=5, label="Waypoints")
    ax.legend(loc="lower right", fontsize=8)
    ax.set(xlabel="X (m)", ylabel="Y (m)")
    ax.set_title(f"RRT* + minimum-snap QP on the paper's Fig. 9 map\n"
                 f"path {row['polyline_length']:.2f} m, travel time {row['total_time']:.1f} s",
                 fontsize=10)
    save(fig, out, "rrt_trajectory.png")

    fig, axs = plt.subplots(2, 1, figsize=(8, 6.4))
    for ax, data, ylim, plural, one, unit in (
            (axs[0], vel, (-0.2, 0.6), "velocities", "velocity", "m/s"),
            (axs[1], acc, (-0.2, 0.2), "accelerations", "acceleration", "m/s$^2$")):
        ax.plot(t, data[:, 0], c=BLUE, label=f"Robot {one} in the x-axis direction")
        ax.plot(t, data[:, 1], "--", c=RED, label=f"Robot {one} in the y-axis direction")
        ax.set(xlim=(0, 70), ylim=ylim, xlabel="time(s)", ylabel=f"{one} ({unit})")
        ax.set_title(f"Robot {plural} in the x and y directions obtained by RRT* + QP", fontsize=10)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="upper right")
    save(fig, out, "rrt_velocity_acceleration.png")

    fig, ax = plt.subplots(figsize=(8, 3.4))
    ax.plot(t, acc[:, 0], c=BLUE, label="Robot acceleration in the x-axis direction")
    ax.plot(t, acc[:, 1], "--", c=RED, label="Robot acceleration in the y-axis direction")
    for sign in (-1, 1):
        ax.axhline(sign * a_max, c="gray", ls=":", lw=1)
    ax.set(xlim=(0, 70), ylim=(-0.25, 0.25), xlabel="time(s)", ylabel="acceleration (m/s$^2$)")
    ax.set_title(f"Robot accelerations obtained by RRT* + QP (dotted: $\\pm${a_max} m/s$^2$ limit)",
                 fontsize=10)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="upper right")
    save(fig, out, "rrt_acceleration.png")
