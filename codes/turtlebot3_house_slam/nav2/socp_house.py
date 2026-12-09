"""The adaptive-time SOCP on the house SLAM map, for every goal and waypoint method of plan_house.py.

The SOCP is socp_any_map.solve() (trajectory/adaptive_time.solve_shortest_time), unchanged, the same one as for
the random maps: true ||v|| <= V_MAX and ||a|| <= A_MAX at 20 points along every segment, minimum snap, and the
smallest time scale alpha (bisection) that keeps them, i.e. the shortest total time within the limits.
Everything else (waypoints from plan_house.py, collision check on the SLAM map, refinement, figures) is
qp_house.py's, so the two can be compared directly.

Run (first: python plan_house.py):
    python socp_house.py
    python socp_house.py --alpha 1          # fixed time scale, the same timing as the paper's QP
    python socp_house.py --timing trapezoid
Output, in nav2/socp_house/<map name>[_settings]/: the same files as qp_house.py (summary.csv has alpha).
"""
import qp_house as qh                 # sets the import paths; the house map, refinement, checks and figures
import socp_any_map as socpm          # the SOCP, unchanged

# Limits: edit these numbers to change them for every run (or override one run with --v-max/--a-max/--v-ref)
V_MAX = 0.5     # m/s,   speed limit (paper Table 3), the same as qp_house.py
A_MAX = 0.2     # m/s^2, acceleration limit (paper Table 3)
V_REF = 0.2     # m/s,   base segment time d / V_REF, scaled by alpha (the same timing as the QP)
DEFAULT_LIMITS = (V_MAX, A_MAX, V_REF)
# SOCP solver: the best setting of settings_tests/socp (within the limits in every case, the fastest that is;
# 10 samples breaks the limits, 40 samples costs 2-3x the time). Edit here, or override one run with
# --clarabel-tol / --samples / --alpha-tol / --clarabel-max-iter.
SOCP_TOL = 1e-8          # solver accuracy
SAMPLES = 20             # points per segment where ||v|| and ||a|| are constrained
ALPHA_TOL = 1e-3         # the bisection on alpha stops when its bracket is narrower than this
SOCP_MAX_ITER = 200      # solver steps per SOCP solve (8 or fewer makes alpha, and the time, larger)
SOCP_DEFAULTS = dict(socp_tol=SOCP_TOL, samples=SAMPLES, alpha_tol=ALPHA_TOL, socp_max_iter=SOCP_MAX_ITER)


def solver_for(a):
    socpm.V_MAX, socpm.A_MAX, socpm.V_REF = a.v_max, a.a_max, a.v_ref      # the SOCP reads these
    return lambda w: socpm.solve(w, a.alpha, a.timing)


def main():
    qh.run_house("SOCP", solver_for, DEFAULT_LIMITS, out_root="socp_house", solver_defaults=SOCP_DEFAULTS,
                 extra_args=[(("--alpha",), dict(type=float, default=None,
                                                  help="fix the time scale (default: smallest feasible, by bisection)")),
                             (("--timing",), dict(choices=["nominal", "trapezoid"], default="nominal",
                                                  help="base times: d / v_ref (as the QP) or stop at every waypoint"))],
                 tag_extra=lambda a: ("" if a.alpha is None else f"_alpha{a.alpha:g}") +
                                     ("" if a.timing == "nominal" else "_trapezoid"))


if __name__ == "__main__":
    main()
