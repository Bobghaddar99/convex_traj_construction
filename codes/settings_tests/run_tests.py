"""Four tests of the QP and SOCP solver settings, on a random map and on the house SLAM map.

Each test runs the same four scripts with its own settings (path_search/solver_settings.py options):
    path:  path_search/qp_any_map.py, socp_any_map.py           on path_search/results/grid_map_1.txt, all 5 planners
    house: turtlebot3_house_slam/nav2/qp_house.py, socp_house.py on the saved SLAM map, all 5 planners, goals A B C
and writes them to <test>/path_qp, <test>/path_socp, <test>/house_qp, <test>/house_socp.
The house waypoints are planned once (plan_house.py) into plans/ and used by every test.

    1_default       the settings always used: QP OSQP then Clarabel, Clarabel tol 1e-8, 20 samples, alpha tol 1e-3
    2_qp_clarabel   QP solved by Clarabel directly
    3_socp_strict   SOCP: 40 samples per segment, alpha tolerance 1e-4
    4_loose_fast    loose: Clarabel tol 1e-5, OSQP eps 1e-5, 10 samples per segment

Run (with the conda python, it needs `pathfinding`):
    python run_tests.py              # all four tests, about 6-8 minutes
    python run_tests.py 2_qp_clarabel
Output here: <test>/..., summary.csv (one row per test, part, goal and planner), summary.md, summary.png
"""
import csv
import os
import subprocess
import sys
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CODES = os.path.dirname(HERE)
PATH = os.path.join(CODES, "path_search")
NAV2 = os.path.join(CODES, "turtlebot3_house_slam", "nav2")
GRID_MAP = os.path.join(PATH, "results", "grid_map_1.txt")
PLANS = os.path.join(HERE, "plans")

TESTS = {   # options for the QP scripts and for the SOCP scripts (each script has only its own solver's options)
    "1_default": dict(qp=[], socp=[]),
    "2_qp_clarabel": dict(qp=["--qp-solver", "clarabel"], socp=[]),
    "3_socp_strict": dict(qp=[], socp=["--samples", "40", "--alpha-tol", "1e-4"]),
    "4_loose_fast": dict(qp=["--osqp-eps", "1e-5"], socp=["--socp-tol", "1e-5", "--samples", "10"]),
}
PARTS = {   # name: (folder to run in, script, its fixed arguments)
    "path_qp": (PATH, "qp_any_map.py", [GRID_MAP, "--repeats", "3"]),
    "path_socp": (PATH, "socp_any_map.py", [GRID_MAP, "--repeats", "3"]),
    "house_qp": (NAV2, "qp_house.py", ["--plans", PLANS]),
    "house_socp": (NAV2, "socp_house.py", ["--plans", PLANS]),
}
COLORS = {"1_default": "#257de0", "2_qp_clarabel": "#f47230", "3_socp_strict": "#00b894", "4_loose_fast": "#f2a600"}


def run(cmd, cwd, log):
    t0 = time.perf_counter()
    with open(log, "w") as f:
        rc = subprocess.run(cmd, cwd=cwd, stdout=f, stderr=subprocess.STDOUT).returncode
    return rc, time.perf_counter() - t0


def main():
    tests = sys.argv[1:] or list(TESTS)
    if not os.path.isdir(PLANS):
        print("planning the house waypoints once (plan_house.py)...", flush=True)
        rc, _ = run([sys.executable, "plan_house.py", "--repeats", "3", "--out", PLANS], NAV2, os.path.join(HERE, "plans.log"))
        if rc:
            sys.exit(f"plan_house.py failed, see {HERE}/plans.log")

    timing = []
    for test in tests:
        for part, (cwd, script, fixed) in PARTS.items():
            out = os.path.join(HERE, test, part)
            os.makedirs(out, exist_ok=True)
            opts = TESTS[test]["qp" if part.endswith("_qp") else "socp"]
            with open(os.path.join(out, "command.txt"), "w") as f:      # the settings of this run, exactly
                f.write(f"test: {test}\nsettings: {' '.join(opts) or '(the defaults at the top of the script)'}\n"
                        f"command (run in {cwd}):\n  python {script} {' '.join(fixed + opts)} --out {out}\n")
            rc, secs = run([sys.executable, script, *fixed, *opts, "--out", out], cwd, os.path.join(out, "run.log"))
            timing.append(dict(test=test, part=part, settings=" ".join(opts) or "(defaults)",
                               returncode=rc, wall_time_s=round(secs, 1)))
            print(f"{test:<15} {part:<11} {'ok' if rc == 0 else 'FAILED (see run.log)':<20} {secs:6.1f} s", flush=True)
    with open(os.path.join(HERE, "timing.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, timing[0].keys())
        w.writeheader()
        w.writerows(timing)

    # one row per test, part, goal and planner, from each run's summary.csv
    rows = []
    for test in TESTS:
        for part in PARTS:
            folder = os.path.join(HERE, test, part)
            files = [os.path.join(folder, "summary.csv")] + \
                    [os.path.join(folder, f) for f in os.listdir(folder) if f.endswith("_summary.csv")] \
                if os.path.isdir(folder) else []
            for path in files:
                if not os.path.exists(path):
                    continue
                for r in csv.DictReader(open(path)):
                    rows.append(dict(test=test, part=part, goal=r["goal"] if part.startswith("house") else "grid_map_1",
                                     method=r["method"],
                                     alpha=r.get("alpha", ""), total_time_s=float(r["total_time_s"]),
                                     peak_speed=float(r["peak_speed"]), peak_acc=float(r["peak_acc"]),
                                     acc_over_pct=float(r["acc_over_pct"]), solve_time_ms=float(r["solve_time_ms"])))
    if not rows:
        sys.exit("no results")
    with open(os.path.join(HERE, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)

    # summary table per test and part
    times = {(t["test"], t["part"]): t["wall_time_s"] for t in timing}
    lines = ["| test | part | runs | mean total time (s) | max peak \\|a\\| | max over limit | mean solve (ms) | wall time (s) |",
             "|---|---|---|---|---|---|---|---|"]
    agg = []
    for test in TESTS:
        for part in PARTS:
            rs = [r for r in rows if r["test"] == test and r["part"] == part]
            if not rs:
                continue
            a = dict(test=test, part=part, runs=len(rs), mean_time=np.mean([r["total_time_s"] for r in rs]),
                     max_acc=max(r["peak_acc"] for r in rs), max_over=max(r["acc_over_pct"] for r in rs),
                     solve_ms=np.mean([r["solve_time_ms"] for r in rs]), wall=times.get((test, part), float("nan")))
            agg.append(a)
            lines.append(f"| {test} | {part} | {a['runs']} | {a['mean_time']:.2f} | {a['max_acc']:.4f} | "
                         f"{a['max_over']:.1f}% | {a['solve_ms']:.0f} | {a['wall']:.1f} |")
    settings = "\n".join(f"- `{t}`: QP {' '.join(v['qp']) or '(defaults)'}; SOCP {' '.join(v['socp']) or '(defaults)'}"
                         for t, v in TESTS.items())
    text = ("# Solver settings tests\n\n" + settings + "\n\n" + "\n".join(lines) +
            "\n\nmean total time: of the trajectories; max peak |a| / over limit: worst trajectory (limit 0.2 m/s^2); "
            "mean solve: per trajectory, including the SOCP's bisection; wall time: the whole script.\n")
    open(os.path.join(HERE, "summary.md"), "w").write(text)
    print("\n" + text)

    # figure: per part, one bar per test for total time, worst |a|, solve time
    panels = [("Mean trajectory time (s)", "mean_time", "{:.1f}"), ("Worst peak |a| (m/s²)", "max_acc", "{:.3f}"),
              ("Mean solve time per trajectory (ms)", "solve_ms", "{:.0f}")]
    fig, axes = plt.subplots(len(PARTS), 3, figsize=(16, 2.4 * len(PARTS) + 1.2), squeeze=False)
    for row, part in zip(axes, PARTS):
        for ax, (head, key, fmt) in zip(row, panels):
            items = [a for a in agg if a["part"] == part]
            y = np.arange(len(items))[::-1]
            top = max([a[key] for a in items] + ([0.2] if key == "max_acc" else [0])) or 1
            for yi, a in zip(y, items):
                ax.barh(yi, a[key], height=.62, color=COLORS[a["test"]], edgecolor="white")
                ax.text(a[key] + .02 * top, yi, fmt.format(a[key]), va="center", fontsize=8)
            if key == "max_acc":
                ax.axvline(0.2, c="#d03b3b", ls="--", lw=1.2)
            ax.set_yticks(y, [a["test"] for a in items], fontsize=8)
            ax.set_xlim(0, 1.3 * top)
            ax.set_title(f"{part}: {head}", fontsize=9, loc="left")
            ax.grid(axis="x", color="#e1e0d9", lw=.5)
            ax.set_axisbelow(True)
            ax.spines[["top", "right"]].set_visible(False)
            ax.tick_params(labelsize=8)
    fig.suptitle("QP and SOCP solver settings: four tests (red dashed: |a| limit 0.2)", fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, .96))
    fig.savefig(os.path.join(HERE, "summary.png"), dpi=130)
    plt.close(fig)
    print("written to", HERE)


if __name__ == "__main__":
    main()
