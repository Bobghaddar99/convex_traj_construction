"""Collects the numbers and figure sizes the QP-settings deck shows, from ../summary.csv and the figures."""
import csv, json, os, statistics
from PIL import Image
HERE = os.path.dirname(os.path.abspath(__file__))
OSQP = os.path.dirname(HERE)
import importlib.util
spec = importlib.util.spec_from_file_location("t", os.path.join(OSQP, "run_osqp_tests.py"))
t = importlib.util.module_from_spec(spec); spec.loader.exec_module(t)
rows = list(csv.DictReader(open(os.path.join(OSQP, "summary.csv"))))
out = dict(reference=t.REF, configs=[], cases=[], images={})
for name, s in t.TESTS.items():
    entry = dict(name=name, eps=s["osqp_eps"], max_iter=s["osqp_max_iter"], note=s.get("note", ""))
    for part in ("path", "house"):
        rs = [r for r in rows if r["config"] == name and r["part"] == part]
        steps = [int(r["steps"]) for r in rs if r["steps"].isdigit()]
        entry[part] = dict(n=len(rs), steps_median=statistics.median(steps) if steps else None,
                           steps_max=max(steps) if steps else None,
                           ms_mean=round(statistics.mean(float(r["solve_time_ms"]) for r in rs), 1) if rs else None,
                           dev_max_um=round(max(float(r["max_deviation_cm"]) for r in rs) * 1e4, 2) if rs else None,
                           capped=sum(r["status"] == "user_limit" for r in rs),
                           statuses=sorted({r["status"] for r in rs}))
    out["configs"].append(entry)
ref = [r for r in rows if r["config"] == t.REF]
for r in ref:
    out["cases"].append(dict(part=r["part"], goal=r["goal"], method=r["method"], peak_acc=float(r["peak_acc"]),
                             peak_speed=float(r["peak_speed"]), total=float(r["total_time_s"]),
                             over_a_pct=float(r["time_over_a_pct"]), breaks=r["breaks_limit"] == "True"))
converged = [r for r in rows if r["status"] in ("optimal", "optimal_inaccurate") and r["config"] != t.REF]
out["max_dev_converged_um"] = round(max(float(r["max_deviation_cm"]) for r in converged) * 1e4, 3)
for f in ("paths_house_diagonal_B.png", "paths_path_diagonal.png", "paths_house_rrt_B.png", "summary.png"):
    out["images"][f] = Image.open(os.path.join(OSQP, f)).size
json.dump(out, open(os.path.join(HERE, "data.json"), "w"), indent=1)
print("data.json written:", len(rows), "rows,", len(out["configs"]), "settings")
