"""QP vs SOCP vs Nav2's DWA on the house SLAM map, from results ALREADY SAVED. Runs no solver and no Gazebo.

Reads
    QP     nav2/qp_house/<map>/     (qp_house.py)       summary.csv + <method>/<goal>_trajectory.csv
    SOCP   nav2/socp_house/<map>/   (socp_house.py)     the same files
    DWA    Nav2 trials in Gazebo (run_goals.py), each setting run 3 times:
             nav2/results/house_<method>/<setting>_run<k>/<goal>.npz    (step 4, any planner's waypoints)
             nav2/results/diagonal/<setting>_run<k>/<goal>.npz          (the saved Diagonal A* trials)
             nav2/results/<setting>_run<k>/<goal>.npz                   (Nav2's own NavFn plan, as "NavFn (Nav2)")
           <setting>: paper (Table 3, stock weights) and optimized (the alternative weights)

Every trajectory is judged the same way, against the QP/SOCP limits (0.5 m/s, 0.2 m/s^2 by default):
    time        QP/SOCP: trajectory time; DWA: mean over the runs that reached the goal
    peak |v|    QP/SOCP: exact; DWA: largest commanded speed
    peak |a|    acceleration vector; DWA: sqrt((dv/dt)^2 + (v*w)^2) of the commands, every 0.1 s
                (the change of speed AND the sideways part of turning)
    in non-free / clearance   from the trajectory (DWA: the localized pose) on the SLAM map
DWA's own limits are Table 3's (2 m/s, 0.5 m/s^2), so it is not trying to keep the OTPWR ones.

Run:
    python compare_house.py                       # every planner that has QP/SOCP results
    python compare_house.py --method diagonal     # the planner for the profile and path figures
Output, in nav2/compare_house/<map>/:
    comparison.png   bars per goal and planner: time, peak |v|, peak |a|, smallest clearance (limits dashed)
    profiles.png     |v| and |a| against time for one planner (--method), every goal, every controller
    paths.png        the trajectories of one planner on the map, every goal
    summary.csv      one row per goal, planner and controller
"""
import argparse
import csv
import glob
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D

import qp_house as qh                       # the house map and its clearance (sets the import paths)
import plan_house as ph

HERE = os.path.dirname(os.path.realpath(__file__))
DT = 0.1                                    # Nav2 sends one command per 0.1 s of simulated time
NAVFN = ("navfn", "NavFn (Nav2)")
CONTROLLERS = {"qp": ("QP", "#257de0"), "socp": ("SOCP", "#f2a600"),
               "paper": ("DWA paper (Nav2, Table 3)", "#f47230"),
               "optimized": ("DWA alternative weights (Nav2)", "#00b894")}
INK, MUTED, GRID, RED = "#0b0b0b", "#52514e", "#e1e0d9", "#d03b3b"


def read_smoother(folder, controller, house):
    """{(goal, method short): measures and the sampled trajectory} from qp_house.py / socp_house.py output."""
    out = {}
    path = os.path.join(folder, "summary.csv")
    if not os.path.exists(path):
        return out, None
    short = {label: s for s, (label, _) in ph.METHODS.items()}
    rows = list(csv.DictReader(open(path)))
    for r in rows:
        s = short.get(r["method"])
        f = os.path.join(folder, s, r["goal"] + "_trajectory.csv")
        if s is None or not os.path.exists(f):
            continue
        d = np.loadtxt(f, delimiter=",", skiprows=1, ndmin=2)
        out[r["goal"], s] = dict(
            controller=controller, ok=float(r["time_in_obstacle_s"]) == 0, runs="1/1", time_s=float(r["total_time_s"]),
            peak_speed=float(r["peak_speed"]), peak_acc=float(r["peak_acc"]),
            time_in_obstacle_s=float(r["time_in_obstacle_s"]), min_clearance_m=float(r["min_clearance_m"]),
            t=d[:, 0], pos=d[:, 1:3], speed=np.hypot(d[:, 3], d[:, 4]), acc=np.hypot(d[:, 5], d[:, 6]),
            extra=f"alpha {r['alpha']}" if r.get("alpha") else "")
    limits = (float(rows[0]["v_max"]), float(rows[0]["a_max"])) if rows else None
    return out, limits


def load_trial(path, house):
    """One Nav2 trial: drop the final stop Nav2 adds (as dwa_figures.py), |a| from the commands."""
    z = dict(np.load(path, allow_pickle=True))
    c = z["cmd"]
    n = len(c)
    while n > 1 and c[n - 1, 2] == 0 and c[n - 1, 3] == 0:
        n -= 1
    v, w = c[:n, 2], c[:n, 3]
    a_along = np.diff(np.r_[0.0, v]) / DT
    acc = np.hypot(a_along, v * w)                  # change of speed + sideways (centripetal) part
    pos = z["pose"][:, 1:3] if z["pose"].size else np.zeros((0, 2))
    clear = house.clearance(pos) if len(pos) else np.array([np.nan])
    pose_t = z["pose"][:, 0] if z["pose"].size else np.zeros(0)
    in_obst = float(np.sum(np.diff(np.r_[pose_t, pose_t[-1:]])[clear <= 0])) if len(pos) else 0.0
    return dict(reached=str(z["result"]) == "reached", time_s=float(z["time_s"]),
                t=np.arange(1, n + 1) * DT, pos=pos, speed=np.abs(v), acc=acc,
                peak_speed=float(np.abs(v).max()) if n else 0.0, peak_acc=float(acc.max()) if n else 0.0,
                in_obstacle=in_obst, min_clearance=float(np.nanmin(clear)))


def read_dwa(house, goals):
    """{(goal, method short, setting): summary over the runs, and the first reaching run for the figures}."""
    folders = {s: os.path.join(HERE, "results", f"house_{s}") for s in ph.METHODS}
    folders.setdefault("diagonal", None)
    sources = []
    for s, f in folders.items():
        if f and os.path.isdir(f):
            sources.append((s, f))
    if not any(s == "diagonal" for s, _ in sources) and os.path.isdir(os.path.join(HERE, "results", "diagonal")):
        sources.append(("diagonal", os.path.join(HERE, "results", "diagonal")))
    if glob.glob(os.path.join(HERE, "results", "paper_run*")):
        sources.append((NAVFN[0], os.path.join(HERE, "results")))
    out = {}
    for short, folder in sources:
        for setting in ("paper", "optimized"):
            for goal in goals:
                trials = [load_trial(p, house) for p in sorted(glob.glob(os.path.join(folder, f"{setting}_run*",
                                                                                      goal + ".npz")))]
                if not trials:
                    continue
                ok = [t for t in trials if t["reached"]]
                shown = ok[0] if ok else min(trials, key=lambda t: t["time_s"])
                out[goal, short, setting] = dict(
                    controller=CONTROLLERS[setting][0], ok=bool(ok) and all(t["in_obstacle"] == 0 for t in ok),
                    runs=f"{len(ok)}/{len(trials)}", time_s=float(np.mean([t["time_s"] for t in ok])) if ok else None,
                    peak_speed=max(t["peak_speed"] for t in trials), peak_acc=max(t["peak_acc"] for t in trials),
                    time_in_obstacle_s=max(t["in_obstacle"] for t in trials),
                    min_clearance_m=min(t["min_clearance"] for t in trials),
                    t=shown["t"], pos=shown["pos"], speed=shown["speed"], acc=shown["acc"],
                    extra=f"{len(ok)}/{len(trials)} runs reached; figures: "
                          + ("first reaching run" if ok else "fastest failed run"))
    return out


def label_of(short):
    return NAVFN[1] if short == NAVFN[0] else ph.METHODS[short][0]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", default=os.path.join(ph.ROOT, "maps", "turtlebot3_house.yaml"))
    ap.add_argument("--qp", help="qp_house.py output (default nav2/qp_house/<map name>)")
    ap.add_argument("--socp", help="socp_house.py output (default nav2/socp_house/<map name>)")
    ap.add_argument("--method", default="diagonal", choices=list(ph.METHODS),
                    help="planner for the profile and path figures (default: diagonal, which has saved DWA trials)")
    ap.add_argument("--v-max", type=float, help="judge against this speed limit (default: the QP/SOCP runs')")
    ap.add_argument("--a-max", type=float, help="judge against this acceleration limit")
    ap.add_argument("--out", help="output folder (default nav2/compare_house/<map name>)")
    a = ap.parse_args()

    house = qh.HouseMap(a.map)
    name = os.path.splitext(os.path.basename(a.map))[0]
    qp, lim_q = read_smoother(a.qp or os.path.join(HERE, "qp_house", name), "QP", house)
    socp, lim_s = read_smoother(a.socp or os.path.join(HERE, "socp_house", name), "SOCP", house)
    if not qp and not socp:
        raise SystemExit("no QP/SOCP results: run  python qp_house.py  and  python socp_house.py  first")
    v_lim, a_lim = a.v_max or (lim_q or lim_s)[0], a.a_max or (lim_q or lim_s)[1]
    goals = sorted({g for g, _ in list(qp) + list(socp)})
    dwa = read_dwa(house, goals)

    # rows: one per goal, planner, controller
    rows = []
    for (g, s), m in qp.items():
        rows.append(dict(goal=g, method=s, ckey="qp", **m))
    for (g, s), m in socp.items():
        rows.append(dict(goal=g, method=s, ckey="socp", **m))
    for (g, s, setting), m in dwa.items():
        rows.append(dict(goal=g, method=s, ckey=setting, **m))
    for r in rows:
        r["within_limits"] = r["peak_speed"] <= 1.01 * v_lim and r["peak_acc"] <= 1.01 * a_lim
    order = list(ph.METHODS) + [NAVFN[0]]
    methods = [s for s in order if any(r["method"] == s for r in rows)]

    out = a.out or os.path.join(HERE, "compare_house", name)
    os.makedirs(out, exist_ok=True)
    fields = ["goal", "method", "controller", "runs", "ok", "within_limits", "time_s", "peak_speed", "peak_acc",
              "time_in_obstacle_s", "min_clearance_m", "extra"]
    with open(os.path.join(out, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fields, extrasaction="ignore")
        w.writeheader()
        for r in sorted(rows, key=lambda r: (r["goal"], order.index(r["method"]), list(CONTROLLERS).index(r["ckey"]))):
            w.writerow({**r, "method": label_of(r["method"])})

    print(f"{name}: judged against |v| <= {v_lim:g} m/s, |a| <= {a_lim:g} m/s^2 "
          f"(DWA's own limits: Table 3, 2 m/s and 0.5 m/s^2)\n")
    print(f"{'goal':<18} {'planner':<21} {'controller':<31} {'runs':>5} {'goal ok':>8} {'limits':>7} "
          f"{'time s':>7} {'|v|':>5} {'|a|':>5} {'clear m':>8}")
    for g in goals:
        for s in methods:
            for ck in CONTROLLERS:
                r = next((r for r in rows if r["goal"] == g and r["method"] == s and r["ckey"] == ck), None)
                if r is None:
                    continue
                t = "-" if r["time_s"] is None else f"{r['time_s']:.1f}"
                print(f"{g:<18} {label_of(s):<21} {CONTROLLERS[ck][0]:<31} {r['runs']:>5} "
                      f"{'yes' if r['ok'] else 'no':>8} {'ok' if r['within_limits'] else 'OVER':>7} {t:>7} "
                      f"{r['peak_speed']:>5.2f} {r['peak_acc']:>5.2f} {r['min_clearance_m']:>8.2f}")
        print()

    # ---- comparison bars: groups = goal x planner, bars = controllers
    panels = [("Time to goal (s)", "time_s", "{:.1f}", None), ("Peak |v| (m/s)", "peak_speed", "{:.2f}", v_lim),
              ("Peak |a| (m/s²)", "peak_acc", "{:.2f}", a_lim), ("Smallest clearance (m)", "min_clearance_m", "{:.2f}", None)]
    groups = [(g, s) for g in goals for s in methods if any(r["goal"] == g and r["method"] == s for r in rows)]
    nb = len(CONTROLLERS) + 1
    fig, axes = plt.subplots(1, 4, figsize=(19, 1.8 + 0.27 * nb * len(groups)), sharey=True)
    for ax, (heading, key, fmt, limit) in zip(axes, panels):
        vals = [r[key] for r in rows if r[key] is not None and np.isfinite(r[key])]
        top = max(vals + [limit or 0]) or 1
        for gi, (g, s) in enumerate(groups):
            for ci, ck in enumerate(CONTROLLERS):
                r = next((r for r in rows if r["goal"] == g and r["method"] == s and r["ckey"] == ck), None)
                y = -(gi * nb + ci)
                if r is None:
                    continue
                if r[key] is None:
                    ax.text(0, y, f"  {r['runs']} reached", va="center", fontsize=6.5, color=MUTED)
                    continue
                ax.barh(y, r[key], height=0.8, color=CONTROLLERS[ck][1], edgecolor="white", linewidth=1)
                ax.text(r[key] + .02 * top, y, fmt.format(r[key]) + ("" if r["ok"] else " ✗")
                        + (f" ({r['runs']})" if ck in ("paper", "optimized") and key == "time_s" else ""),
                        va="center", fontsize=6.5, color=INK)
        if limit:
            ax.axvline(limit, c=RED, ls="--", lw=1.3)
            ax.text(limit, 1.0, f" limit {limit:g}", transform=ax.get_xaxis_transform(), color=RED, fontsize=8,
                    va="bottom")
        ax.set_xlim(0, 1.3 * top)
        ax.set_title(heading, fontsize=10, color=INK, loc="left", pad=12)
        ax.grid(axis="x", color=GRID, lw=.5)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(labelsize=7, colors=MUTED)
    axes[0].set_yticks([-(gi * nb + (len(CONTROLLERS) - 1) / 2) for gi in range(len(groups))],
                       [f"{g.split('_')[0]}: {label_of(s)}" for g, s in groups], fontsize=8)
    fig.legend(handles=[Line2D([], [], color=c, lw=7, label=l) for l, c in CONTROLLERS.values()],
               loc="lower center", ncol=4, frameon=False, fontsize=9)
    fig.suptitle(f"{name}: QP vs SOCP vs Nav2 DWA on the same planners' waypoints "
                 f"(✗ = collided or failed; DWA: reached runs/runs)", fontsize=11)
    fig.tight_layout(rect=(0, .04, 1, .95))
    fig.savefig(os.path.join(out, "comparison.png"), dpi=130)
    plt.close(fig)

    # ---- profiles and paths for one planner
    s = a.method
    fig, axes = plt.subplots(len(goals), 2, figsize=(15, 2.8 * len(goals) + 1.2), squeeze=False)
    for row, g in zip(axes, goals):
        for ck, (cl, color) in CONTROLLERS.items():
            r = next((r for r in rows if r["goal"] == g and r["method"] == s and r["ckey"] == ck), None)
            if r is None:
                continue
            lw = 1.7 if ck in ("qp", "socp") else 0.8
            row[0].plot(r["t"], r["speed"], c=color, lw=lw)
            row[1].plot(r["t"], r["acc"], c=color, lw=lw)
        # DWA's sudden stops reach several m/s^2: cap the axis so the QP/SOCP curves stay readable
        peaks = [r["acc"].max() for r in rows if r["goal"] == g and r["method"] == s and len(r["acc"])]
        cap = 4 * a_lim
        if peaks and max(peaks) > cap:
            row[1].set_ylim(0, cap)
            row[1].text(0.99, 0.95, f"DWA peaks up to {max(peaks):.1f} m/s² (off scale)", transform=row[1].transAxes,
                        ha="right", va="top", fontsize=8, color=MUTED)
        for ax, limit, unit in ((row[0], v_lim, "|v| (m/s)"), (row[1], a_lim, "|a| (m/s²)")):
            ax.axhline(limit, c=RED, ls="--", lw=1.4)
            ax.annotate(f"limit {limit:g}", (1, limit), xycoords=("axes fraction", "data"), xytext=(-4, 4),
                        textcoords="offset points", ha="right", fontsize=8, color=RED)
            ax.set_ylabel(f"{g.split('_')[0]}: {unit}", fontsize=8)
            ax.grid(color=GRID, lw=.5)
            ax.set_axisbelow(True)
            ax.spines[["top", "right"]].set_visible(False)
            ax.tick_params(labelsize=8, colors=MUTED)
    axes[0][0].set_title("Speed", fontsize=10)
    axes[0][1].set_title("Acceleration (vector norm; DWA: dv/dt and turning)", fontsize=10)
    for ax in axes[-1]:
        ax.set_xlabel("time (s)")
    fig.legend(handles=[Line2D([], [], color=c, lw=2, label=l) for l, c in CONTROLLERS.values()]
               + [Line2D([], [], color=RED, ls="--", lw=1.4, label="limit")],
               loc="lower center", ncol=5, frameon=False, fontsize=9)
    fig.suptitle(f"{name}, {label_of(s)} waypoints: speed and acceleration (DWA: one run per setting)", fontsize=11)
    fig.tight_layout(rect=(0, .05, 1, .95))
    fig.savefig(os.path.join(out, "profiles.png"), dpi=130)
    plt.close(fig)

    fig, axes = plt.subplots(1, len(goals), figsize=(6.5 * len(goals), 6.4), squeeze=False)
    for ax, g in zip(axes[0], goals):
        ax.imshow(house.image, cmap="gray", vmin=0, vmax=255, extent=house.extent, interpolation="nearest")
        pts = []
        for ck, (cl, color) in CONTROLLERS.items():
            r = next((r for r in rows if r["goal"] == g and r["method"] == s and r["ckey"] == ck), None)
            if r is None or not len(r["pos"]):
                continue
            ax.plot(*r["pos"].T, c=color, lw=1.8 if ck in ("qp", "socp") else 1.1, label=cl)
            pts.append(r["pos"])
        if pts:
            p = np.vstack(pts)
            lo, hi = p.min(axis=0) - 1, p.max(axis=0) + 1
            ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]))
        ax.set_aspect("equal")
        ax.set_title(g.replace("_", " "), fontsize=11)
        ax.legend(loc="best", fontsize=7, framealpha=0.85)
    fig.suptitle(f"{name}, {label_of(s)} waypoints: QP, SOCP and Nav2 DWA trajectories", fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, .94))
    fig.savefig(os.path.join(out, "paths.png"), dpi=130)
    plt.close(fig)
    print("written to", out)


if __name__ == "__main__":
    main()
