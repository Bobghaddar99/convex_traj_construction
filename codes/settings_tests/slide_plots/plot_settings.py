"""Slide figures of the QP (OSQP) and SOCP settings tests: speed, acceleration (limits dashed) and solve time.

One figure per route and solver, every setting in it:
    left:  speed and acceleration against time for every setting, the limit dashed, x where a setting breaks it
    right: how long each setting took to solve (same colours as the curves)
Reads what ../osqp/run_osqp_tests.py and ../socp/run_socp_tests.py saved; runs no solver.

Run (conda python):  python plot_settings.py
Output here: qp/<map>_<planner>[_<goal>].png, socp/<...>.png  (16:9, 200 dpi: fills a PowerPoint slide)
"""
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path[:0] = [os.path.join(ROOT, "osqp"), os.path.join(ROOT, "socp")]
import run_osqp_tests as QP          # noqa: E402   the QP settings (TESTS) and loader
import run_socp_tests as SOCP        # noqa: E402   the SOCP settings (TESTS) and loader

V_LIM, A_LIM, RED, INK, MUTED = 0.5, 0.2, "#d03b3b", "#1f2a30", "#6b7780"
BROKEN = 1.005                       # a setting breaks a limit when it goes more than 0.5 % above it
PALETTE = ["#1f6fd1", "#e8710a", "#12a37a", "#c2389a", "#7b4fd6", "#b8860b", "#0aa2c0", "#8a5a44", "#5c6bc0",
           "#d6336c"]
NAMES = {"dijkstra": "Dijkstra", "euclidean": "Euclidean A*", "manhattan": "Manhattan A*", "diagonal": "Diagonal A*",
         "rrt": "RRT*"}
CASES = [("path", m, None) for m in ("dijkstra", "euclidean", "manhattan", "diagonal", "rrt")] + \
        [("house", m, g) for m in ("diagonal", "rrt") for g in ("A_south_west_room", "B_middle_room", "C_south_east_room")]
plt.rcParams.update({"font.size": 14, "axes.titlesize": 16, "axes.titleweight": "bold", "axes.spines.top": False,
                     "axes.spines.right": False, "figure.titlesize": 20, "figure.titleweight": "bold"})


def qp_label(c):
    s = QP.TESTS[c]
    lab = f"ε {s['osqp_eps']:.0e}, {s['osqp_max_iter']:,} steps".replace("e-0", "e-")
    return lab + (" (reference)" if c == QP.REFERENCE else f" ({s['note']})" if s.get("note") else "")


def num(v):
    return f"{v:.0e}".replace("e-0", "e-") if 0 < v < 1e-3 else f"{v:g}"


def socp_label(c):
    nice = dict(socp_tol="accuracy", samples="samples", alpha_tol="α tolerance", socp_max_iter="max steps")
    s = {k: v for k, v in SOCP.TESTS[c].items() if k != "note"}
    return "default: 1e-8, 20 samples, α tol 1e-3, 200" if not s else \
        ", ".join(f"{nice[k]} {num(v)}" for k, v in s.items())


SOLVERS = {"qp": dict(mod=QP, ref=QP.REFERENCE, label=qp_label, name="QP (OSQP)"),
           "socp": dict(mod=SOCP, ref=SOCP.REF, label=socp_label, name="SOCP")}


def figure(kind, part, method, goal):
    S = SOLVERS[kind]
    data = {c: S["mod"].load(c, part, method, goal) for c in S["mod"].TESTS}
    data = {c: d for c, d in data.items() if d is not None}
    if not data:
        return
    names = list(data)
    color = {c: (INK if c == S["ref"] else PALETTE[i % len(PALETTE)]) for i, c in enumerate(names)}

    fig = plt.figure(figsize=(13.33, 7.5))
    gs = fig.add_gridspec(2, 3, width_ratios=[0.95, 1.1, 1.05], left=.055, right=.99, top=.84, bottom=.09,
                          hspace=.38, wspace=.32)
    ax_m = fig.add_subplot(gs[:, 0])
    ax_v, ax_a, ax_t = fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, 1]), fig.add_subplot(gs[:, 2])

    # path of every setting on the map, x where that setting is over a limit
    S["mod"].background(ax_m, part)
    for c in names:
        d = data[c]
        ref = c == S["ref"]
        ax_m.plot(*d["pos"].T, color=color[c], lw=4 if ref else 1.4, alpha=.35 if ref else .95, zorder=2 if ref else 3)
        over = (d["speed"] > V_LIM * BROKEN) | (d["acc"] > A_LIM * BROKEN)
        if over.any():
            k = max(1, over.sum() // 25)
            ax_m.scatter(*d["pos"][over][::k].T, marker="x", s=18, lw=1.2, color=color[c], zorder=4)
    allpos = np.vstack([d["pos"] for d in data.values()])
    lo, hi = (np.array([0, 0]), np.array([10, 10])) if part == "path" else (allpos.min(0) - .4, allpos.max(0) + .4)
    ax_m.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), aspect="equal", xlabel="x (m)", ylabel="y (m)")
    ax_m.set_title("path  (x: limit broken)", loc="left")
    t_end = max(d["t"][-1] for d in data.values())
    for ax, key, lim, lab in ((ax_v, "speed", V_LIM, "speed ‖v‖ (m/s)"), (ax_a, "acc", A_LIM, "acceleration ‖a‖ (m/s²)")):
        for c in names:
            d = data[c]
            ref = c == S["ref"]
            ax.plot(d["t"], d[key], color=color[c], lw=4 if ref else 1.6, alpha=.35 if ref else .95,
                    zorder=2 if ref else 3)
            over = d[key] > lim * BROKEN
            if over.any():
                ax.scatter(d["t"][over][::max(1, over.sum() // 25)], d[key][over][::max(1, over.sum() // 25)], marker="x", s=16, lw=1.2, color=color[c], zorder=4)
        ax.axhline(lim, color=RED, ls="--", lw=2, zorder=5)
        ax.text(t_end, lim, f"limit {lim:g}", color=RED, ha="right", va="bottom", fontsize=13, fontweight="bold", zorder=6,
                bbox=dict(facecolor="white", edgecolor="none", pad=1.5, alpha=.9))
        ax.set(xlim=(0, t_end), ylim=(0, max(lim, max(d[key].max() for d in data.values())) * 1.18), ylabel=lab)
        ax.grid(True, color="#e4e8eb")
    ax_v.set_title("speed", loc="left")
    ax_a.set_title("acceleration  (x: limit broken)", loc="left")
    ax_a.set_xlabel("time (s)")

    # solve time per setting, horizontal bars in the curve colours
    y = np.arange(len(names))[::-1]
    ms = [data[c]["ms"] for c in names]
    ax_t.set_axisbelow(True)
    ax_t.barh(y, ms, color=[color[c] for c in names], height=.62, alpha=.9)
    log = max(ms) / max(min(ms), 1e-9) > 30
    if log:
        ax_t.set_xscale("log")
    for yi, c, v in zip(y, names, ms):
        d = data[c]
        broke = d["speed"].max() > V_LIM * BROKEN or d["acc"].max() > A_LIM * BROKEN
        extra = f"  T {d['total']:.1f} s" if kind == "socp" else ""
        if d.get("status", "optimal") != "optimal":         # OSQP did not reach its accuracy (stopped at the cap)
            extra += "  early stop"
        ax_t.text(v * (1.08 if log else 1) + (0 if log else max(ms) * .015), yi,
                  (f"{v / 1000:.2f} s" if v >= 1000 else f"{v:.0f} ms") + extra + ("  ✗ over limit" if broke else ""),
                  va="center", fontsize=11, fontweight="bold", color=RED if broke else INK)
        ax_t.text(0.0, yi + .43, S["label"](c), transform=ax_t.get_yaxis_transform(), fontsize=10.5,
                  color=color[c], va="center", fontweight="bold")
    ax_t.set_yticks([])
    ax_t.set_ylim(-.6, len(names) - .3)
    ax_t.set_xlim(right=(max(ms) * 25) if log else max(ms) * 2.3)
    ax_t.spines["left"].set_visible(False)
    ax_t.set_xlabel("solve time" + (" (ms, log scale)" if log else " (ms)"))
    ax_t.set_title("time to solve", loc="left")
    ax_t.grid(True, axis="x", color="#e4e8eb")

    where = "random grid map" if part == "path" else f"house SLAM map, goal {goal[0]}"
    fig.suptitle(f"{S['name']} settings: {NAMES[method]}, {where}", x=.045, ha="left", y=.97)
    n_broke = sum(d["speed"].max() > V_LIM * BROKEN or d["acc"].max() > A_LIM * BROKEN for d in data.values())
    fig.text(.045, .895, f"{len(data)} settings, {n_broke} {'breaks' if n_broke == 1 else 'break'} a limit. Limits dashed: ‖v‖ ≤ {V_LIM} m/s, ‖a‖ ≤ {A_LIM} m/s²."
             + ("  T: trajectory duration." if kind == "socp" else "  Early stop: OSQP hit its step cap before reaching ε."), color=MUTED, fontsize=14)
    out = os.path.join(HERE, kind)
    os.makedirs(out, exist_ok=True)
    name = f"{part}_{method}" + (f"_{goal[0]}" if goal else "") + ".png"
    fig.savefig(os.path.join(out, name), dpi=200, facecolor="white")
    plt.close(fig)
    print("written", kind + "/" + name)


def main():
    for kind in SOLVERS:
        for case in CASES:
            figure(kind, *case)


if __name__ == "__main__":
    main()
