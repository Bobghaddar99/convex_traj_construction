"""Solver settings of the QP and the SOCP as command-line options, the same in every script.

Used by qp_any_map.py, socp_any_map.py, compare_any_map.py, batch_any_map.py and the house scripts
(nav2/qp_house.py, nav2/socp_house.py). The defaults are the values the code always used, so results only
change when an option is given.

    --qp-solver osqp|clarabel   QP: OSQP first, then Clarabel if OSQP is not accurate (default, as
                                trajectory/path/rrt_star_qp.py), or Clarabel directly
    --osqp-eps 1e-3             QP: OSQP accuracy (eps_abs = eps_rel); was 1e-9, same trajectory to 1 um
    --osqp-max-iter 4000        QP: OSQP step cap; was 400000
    --clarabel-tol 1e-8         QP (Clarabel) and SOCP: duality-gap and feasibility tolerances
    --clarabel-max-iter 200     QP (Clarabel) and SOCP: interior-point step cap ("user_limit" if reached)
    --clarabel-time-limit S     QP (Clarabel) and SOCP: seconds per solve (default: none)
    --alpha-tol 0.001           SOCP: the bisection on alpha stops when its bracket is narrower than this
    --samples 20                SOCP: points per segment where ||v|| and ||a|| are constrained

Note: cvxpy keeps solver settings between solves of the same problem, so every solve here passes the
complete set; never pass only one setting to a single solve.
"""
import math

DEFAULTS = dict(qp_solver="osqp", osqp_eps=1e-3, osqp_max_iter=4000, clarabel_tol=1e-8,
                clarabel_max_iter=200, clarabel_time_limit=math.inf, alpha_tol=1e-3, samples=20)


def add_arguments(ap, defaults=None):
    """defaults: a script's own values at its top (e.g. OSQP_EPS), used instead of DEFAULTS."""
    d = {**DEFAULTS, **(defaults or {})}
    g = ap.add_argument_group("solver settings (defaults: the values always used)")
    g.add_argument("--qp-solver", choices=["osqp", "clarabel", "osqp-only"], default=d["qp_solver"],
                   help="QP: osqp = OSQP first, Clarabel if OSQP is not accurate; clarabel = Clarabel directly; "
                        "osqp-only = OSQP alone, its result kept even when it stops at --osqp-max-iter")
    g.add_argument("--osqp-eps", type=float, default=d["osqp_eps"], help="QP: OSQP accuracy")
    g.add_argument("--osqp-max-iter", type=int, default=d["osqp_max_iter"], help="QP: OSQP step cap")
    g.add_argument("--clarabel-tol", type=float, default=d["clarabel_tol"],
                   help="QP and SOCP: Clarabel gap and feasibility tolerance")
    g.add_argument("--clarabel-max-iter", type=int, default=d["clarabel_max_iter"],
                   help="QP and SOCP: Clarabel step cap")
    g.add_argument("--clarabel-time-limit", type=float, default=d["clarabel_time_limit"],
                   help="QP and SOCP: Clarabel seconds per solve")
    g.add_argument("--alpha-tol", type=float, default=d["alpha_tol"],
                   help="SOCP: bisection on alpha stops when the bracket is narrower than this")
    g.add_argument("--samples", type=int, default=d["samples"],
                   help="SOCP: points per segment where ||v|| and ||a|| are constrained")


def apply(a):
    """Put the chosen settings into the QP (qp_any_map) and the SOCP (adaptive_time)."""
    import adaptive_time as at
    import qp_any_map as qpm
    tol = a.clarabel_tol
    at.CLARABEL_SETTINGS.clear()
    at.CLARABEL_SETTINGS.update(tol_gap_abs=tol, tol_gap_rel=tol, tol_feas=tol, max_iter=a.clarabel_max_iter,
                                time_limit=a.clarabel_time_limit)
    at.ALPHA_TOL = a.alpha_tol
    at.SAMPLES_PER_SEGMENT = a.samples
    import sys
    # a script run directly (python qp_any_map.py) is module __main__, a second copy of qp_any_map:
    # set the QP solver in both, or the running script would keep the defaults
    for mod in {id(m): m for m in (qpm, sys.modules.get("__main__"))}.values():
        if hasattr(mod, "QP_SOLVER"):
            mod.QP_SOLVER.update(first=a.qp_solver, osqp_eps=a.osqp_eps, osqp_max_iter=a.osqp_max_iter)
    changed = {k: getattr(a, k) for k in DEFAULTS if getattr(a, k) != DEFAULTS[k]}
    if changed:
        print("solver settings changed: " + ", ".join(f"{k}={v}" for k, v in changed.items()))
    return changed
