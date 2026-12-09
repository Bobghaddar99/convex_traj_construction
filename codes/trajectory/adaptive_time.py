"""Fastest minimum-snap trajectory that respects true speed and acceleration limits.

Problem
    Each segment i is a 5th-order polynomial p_i(tau) in normalized time tau in [0, 1].
    Its duration is T_i = alpha * Tbar_i, where Tbar_i is a trapezoidal-profile guess and
    alpha is ONE scale factor shared by all segments.

    For a fixed alpha we solve a convex SOCP:
        minimize    sum_i (1 / Tbar_i^7) * integrated squared snap of p_i
        subject to  pass through the waypoints, start and stop at rest,
                    velocity, acceleration and jerk continuous at the junctions,
                    ||p_i'(tau)  / Tbar_i  ||_2 <= V_MAX * alpha      (true speed limit)
                    ||p_i''(tau) / Tbar_i^2||_2 <= A_MAX * alpha^2    (true acceleration limit)
    The limits are checked at SAMPLES_PER_SEGMENT points per segment.

    Writing the limits this way puts alpha only on the right-hand side, so the same
    problem is reused for every alpha. A larger alpha only loosens the limits, so
    feasibility is monotone in alpha and bisection finds the smallest feasible alpha
    (the shortest total time).

    The result is compared with the same SOCP whose limits are checked only at the
    junctions (as in the paper), at the same alpha.

Run:     python adaptive_time.py [waypoints.csv] [--no-show]
         (CSV: two columns x,y in metres, header optional)
Output:  path/results/adaptive_time/example_*

Used on real maps by path/adaptive_time_paper.py and slam/adaptive_time_slam.py.
"""
import argparse
from pathlib import Path

import cvxpy as cp
import matplotlib.pyplot as plt
import numpy as np
from numpy.polynomial import polynomial as poly

from common import angular_velocity, basis, sample_trajectory, save_figure, snap_cost_matrix

OUT_DIR = Path(__file__).resolve().parent / "path" / "results" / "adaptive_time"

V_MAX = 0.25                  # m/s, speed limit
A_MAX = 0.10                  # m/s^2, acceleration limit
GUESS_SPEED = 0.50            # m/s,   trapezoidal profile for the initial durations
GUESS_ACCEL = 0.20            # m/s^2
NOMINAL_SPEED = 0.20          # m/s, default SOCP timing: Tbar_i = d_i / NOMINAL_SPEED (same as the QP)
SAMPLES_PER_SEGMENT = 20
ALPHA_TOL = 1e-3
# Clarabel settings of every SOCP solve (path_search/solver_settings.py can change them; cvxpy keeps
# settings between solves of one problem, so the whole set is passed every time)
CLARABEL_SETTINGS = dict(tol_gap_abs=1e-8, tol_feas=1e-8, tol_gap_rel=1e-8)
STATS = dict(solves=0, steps=0)       # every SOCP solve and its solver steps (read by socp_any_map.py)
MAX_ALPHA = 128.0

EXAMPLE_WAYPOINTS = np.array([[0.0, 0.0], [0.4, 0.0], [0.8, 0.35], [1.2, 0.35], [1.6, 0.0]])


def trapezoid_durations(waypoints, v_max=GUESS_SPEED, a_max=GUESS_ACCEL):
    """Rest-to-rest time of each segment with a trapezoidal (or triangular) speed profile."""
    d = np.linalg.norm(np.diff(waypoints, axis=0), axis=1)
    if np.any(d <= 1e-9):
        raise ValueError("Remove consecutive duplicate waypoints.")
    reaches_v_max = d > v_max ** 2 / a_max
    return np.where(reaches_v_max, d / v_max + v_max / a_max, 2 * np.sqrt(d / a_max))


class TimeScaledMinSnap:
    """The SOCP for a given alpha. Build once, then call solve(alpha) many times."""

    def __init__(self, waypoints, base_durations, v_max=V_MAX, a_max=A_MAX, limits_at="samples"):
        self.base = base_durations
        self.v_max, self.a_max = v_max, a_max
        self.limits_at = limits_at
        n = len(base_durations)
        self.C = [cp.Variable((6, 2), name=f"segment_{i}") for i in range(n)]
        self.v_bound = cp.Parameter(nonneg=True)
        self.a_bound = cp.Parameter(nonneg=True)

        taus = np.linspace(0, 1, SAMPLES_PER_SEGMENT) if limits_at == "samples" else [0.0, 1.0]
        constraints = []
        for i, (C, T) in enumerate(zip(self.C, base_durations)):
            # Pass through the waypoints.
            constraints += [basis(0.0) @ C == waypoints[i],
                            basis(1.0) @ C == waypoints[i + 1]]

            # Smooth junctions. Real-time derivative = tau-derivative / T^r;
            # the common alpha^r cancels, so the base durations are enough.
            if i < n - 1:
                T_next = base_durations[i + 1]
                for r in (1, 2, 3):
                    constraints.append(basis(1.0, r) @ C / T ** r ==
                                       basis(0.0, r) @ self.C[i + 1] / T_next ** r)

            # Speed and acceleration limits (Euclidean norm -> second-order cones).
            for tau in taus:
                velocity = basis(tau, 1) @ C / T
                acceleration = basis(tau, 2) @ C / T ** 2
                constraints += [cp.norm(velocity, 2) <= self.v_bound,
                                cp.norm(acceleration, 2) <= self.a_bound]

        # Start and stop at rest.
        for r in (1, 2):
            constraints += [basis(0.0, r) @ self.C[0] == 0,
                            basis(1.0, r) @ self.C[-1] == 0]

        # True snap cost is sum c'Qc / (alpha*Tbar_i)^7. Dropping the common alpha^-7 and
        # multiplying by min(Tbar)^7 does not change the minimizer; it only helps scaling.
        Q = cp.psd_wrap(snap_cost_matrix(1.0))
        weights = (base_durations.min() / base_durations) ** 7
        cost = sum(w * (cp.quad_form(C[:, 0], Q) + cp.quad_form(C[:, 1], Q))
                   for w, C in zip(weights, self.C))

        self.constraints = constraints
        self.problem = cp.Problem(cp.Minimize(cost), constraints)

    def solve(self, alpha):
        """Coefficients for this alpha, or None if it is infeasible."""
        self.v_bound.value = self.v_max * alpha
        self.a_bound.value = self.a_max * alpha ** 2
        try:
            self.problem.solve(solver=cp.CLARABEL, warm_start=True, **CLARABEL_SETTINGS)
            status = self.problem.status
            STATS["solves"] += 1
            STATS["steps"] += self.problem.solver_stats.num_iters or 0
        except cp.SolverError:
            status = "solver_error"
        print(f"  limits at {self.limits_at:9s} alpha={alpha:.6f}  "
              f"T={alpha * self.base.sum():.4f} s  {status}")

        # Only a proven, checked solution counts as feasible. Anything uncertain
        # (e.g. "infeasible_inaccurate" right at the boundary) counts as infeasible,
        # so the alpha returned by the bisection always has a verified solution.
        if status != cp.OPTIMAL:
            return None
        residual = max(float(np.max(np.abs(c.violation()))) for c in self.constraints)
        if residual > 1e-6:
            print(f"    constraint residual {residual:.3g} too large: counted as infeasible")
            return None
        return np.stack([C.value.copy() for C in self.C])


def find_smallest_alpha(model):
    """Bisection on alpha.

    1. Bracket: starting from alpha = 1, double while infeasible, or halve while
       feasible, until low is infeasible and high is feasible.
    2. Bisect until the bracket is narrower than ALPHA_TOL.
    """
    best = model.solve(1.0)
    if best is None:
        low, high = 1.0, 2.0
        while (best := model.solve(high)) is None:
            if high >= MAX_ALPHA:
                raise RuntimeError("No feasible alpha found; check waypoints and boundary conditions.")
            low, high = high, 2 * high
    else:
        low, high = 0.5, 1.0
        while (candidate := model.solve(low)) is not None:
            if low <= 1 / MAX_ALPHA:
                raise RuntimeError("Alpha keeps shrinking; the limits never become active.")
            high, best = low, candidate
            low /= 2

    while high - low > ALPHA_TOL:
        mid = (low + high) / 2
        candidate = model.solve(mid)
        if candidate is None:
            low = mid
        else:
            high, best = mid, candidate
    return high, best


def peak_on_curve(coeffs, durations, order):
    """Exact maximum of ||order-th derivative|| over the whole trajectory.

    On each segment, the extrema are at the ends or where d/dtau ||p^(r)||^2 = 0.
    Returns (peak value, segment index, tau).
    """
    peak = (-1.0, 0, 0.0)
    for i, (c, T) in enumerate(zip(coeffs, durations)):
        x, y = [poly.polyder(c[:, axis], m=order) / T ** order for axis in (0, 1)]
        norm2 = poly.polyadd(poly.polymul(x, x), poly.polymul(y, y))
        roots = poly.polyroots(poly.polyder(norm2))
        candidates = [0.0, 1.0] + [z.real for z in roots if abs(z.imag) < 1e-7 and 0 < z.real < 1]
        for tau in candidates:
            value = float(np.hypot(poly.polyval(tau, x), poly.polyval(tau, y)))
            if value > peak[0]:
                peak = (value, i, tau)
    return peak


def print_report(name, coeffs, durations, v_max=V_MAX, a_max=A_MAX):
    Q = snap_cost_matrix(1.0)
    cost = sum(np.trace(c.T @ Q @ c) / T ** 7 for c, T in zip(coeffs, durations))
    print(f"\n{name}: total time {durations.sum():.6f} s, snap cost {cost:.8g}")
    for order, limit, label in [(1, v_max, "Speed"), (2, a_max, "Acceleration")]:
        peak, i, tau = peak_on_curve(coeffs, durations, order)
        excess = max(0.0, peak - limit)
        t = durations[:i].sum() + tau * durations[i]
        print(f"  {label:12s} peak {peak:.6f} (limit {limit:.4f}, over by {100 * excess / limit:.3f}%) "
              f"in segment {i + 1} at t = {t:.4f} s")


def nominal_durations(waypoints, speed):
    """Segment length / nominal speed (the QP's constant-speed timing)."""
    d = np.linalg.norm(np.diff(waypoints, axis=0), axis=1)
    if np.any(d <= 1e-9):
        raise ValueError("Remove consecutive duplicate waypoints.")
    return d / speed


def solve_shortest_time(waypoints, v_max, a_max, alpha=None, timing="nominal", v_nominal=NOMINAL_SPEED,
                        allow_violation=False):
    """Guess durations, then solve the SOCP at the smallest feasible alpha (or a fixed one).

    timing  "trapezoid": Tbar_i = rest-to-rest time of segment i (stop at every waypoint)
            "nominal":   Tbar_i = d_i / v_nominal (as the QP)
    allow_violation  with a fixed alpha that is infeasible, solve without the |v| and |a|
                     limits instead of stopping (the result then breaks the limits)
    Returns alpha, coefficients and the final segment durations.
    """
    if timing == "trapezoid":
        base = trapezoid_durations(waypoints, v_max=v_max, a_max=a_max)
        label = "stop at every waypoint"
    elif timing == "nominal":
        base = nominal_durations(waypoints, v_nominal)
        label = f"constant {v_nominal} m/s"
    else:
        raise ValueError(f"Unknown timing {timing!r}")
    print(f"{len(waypoints)} waypoints, {len(base)} segments")
    print(f"Initial guess ({label}): {base.sum():.2f} s")

    model = TimeScaledMinSnap(waypoints, base, v_max, a_max, limits_at="samples")
    if alpha is None:
        print("\nSearching for the smallest alpha:")
        alpha, coeffs = find_smallest_alpha(model)
        print(f"\nSmallest feasible alpha: {alpha:.4f}", end="")
    else:
        coeffs = model.solve(alpha)
        if coeffs is None and allow_violation:
            # Keep the times and the minimum-snap cost, drop the |v| and |a| limits.
            print(f"alpha = {alpha} is infeasible: solving WITHOUT the speed/acceleration limits")
            model.v_max, model.a_max = 1e6, 1e6
            coeffs = model.solve(alpha)
            model.v_max, model.a_max = v_max, a_max
        if coeffs is None:
            raise SystemExit(f"alpha = {alpha} is infeasible; try a larger value.")
        print(f"\nFixed alpha: {alpha:.4f}", end="")
    durations = alpha * base
    print(f"  ->  total time {durations.sum():.2f} s")
    return alpha, coeffs, durations


def print_axis_extremes(times, accelerations):
    for axis, name in ((0, "ax"), (1, "ay")):
        a = accelerations[:, axis]
        print(f"  {name}: max {a.max():+.4f} at t = {times[a.argmax()]:.2f} s, "
              f"min {a.min():+.4f} at t = {times[a.argmin()]:.2f} s  (m/s^2)")


def plot_motion(times, velocities, accelerations, durations, v_max, a_max, title):
    """Speed, acceleration magnitude (against their limits), ax and ay, and angular velocity."""
    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(8, 9))
    rows = [(np.linalg.norm(velocities, axis=1), v_max, "Speed (m/s)"),
            (np.linalg.norm(accelerations, axis=1), a_max, "|Acceleration| (m/s²)")]
    for ax, (data, limit, label) in zip(axes, rows):
        ax.plot(times, data)
        ax.axhline(limit, color="red", linestyle="--", label="Limit")
        ax.set_ylabel(label)
        ax.legend(loc="upper right")

    # x and y components; each one is bounded by the norm limit too.
    axes[2].plot(times, accelerations[:, 0], label="ax")
    axes[2].plot(times, accelerations[:, 1], "--", label="ay")
    for sign in (1, -1):
        axes[2].axhline(sign * a_max, color="red", linestyle="--", linewidth=0.8)
    axes[2].set_ylabel("Acceleration (m/s²)")
    axes[2].legend(loc="upper right")

    axes[3].plot(times, angular_velocity(velocities, accelerations), color="tab:purple")
    axes[3].set(xlabel="Time (s)", ylabel="Angular vel. (rad/s)")
    for ax in axes:
        for t in np.cumsum(durations)[:-1]:
            ax.axvline(t, color="gray", alpha=0.15, linewidth=0.6)
        ax.grid(alpha=0.3)
    fig.suptitle(title)
    fig.tight_layout()
    return fig


def plot_results(waypoints, durations, results):
    fig, axes = plt.subplots(3, 1, figsize=(9, 11), constrained_layout=True)
    for name, coeffs in results:
        t, p, v, a = sample_trajectory(coeffs, durations, points_per_segment=1001, normalized=True)
        axes[0].plot(p[:, 0], p[:, 1], label=name)
        axes[1].plot(t, np.linalg.norm(v, axis=1), label=name)
        axes[2].plot(t, np.linalg.norm(a, axis=1), label=name)

    axes[0].plot(waypoints[:, 0], waypoints[:, 1], "ko--", label="Waypoints")
    axes[0].set(xlabel="x (m)", ylabel="y (m)", aspect="equal")
    for ax, limit, label in [(axes[1], V_MAX, "Speed (m/s)"), (axes[2], A_MAX, "Acceleration (m/s²)")]:
        ax.axhline(limit, color="red", linestyle="--", label="Limit")
        for t in np.cumsum(durations)[:-1]:
            ax.axvline(t, color="gray", alpha=0.25)
        ax.set(xlabel="Time (s)", ylabel=label)
    for ax in axes:
        ax.grid(True)
        ax.legend()
    return fig


def load_waypoints(csv_path):
    if csv_path is None:
        print("No CSV given: using the example waypoints.")
        waypoints = EXAMPLE_WAYPOINTS
    else:
        waypoints = np.genfromtxt(csv_path, delimiter=",", ndmin=2)
        if len(waypoints) and np.all(np.isnan(waypoints[0])):
            waypoints = waypoints[1:]           # skip the header row
    if waypoints.ndim != 2 or waypoints.shape[1] != 2 or len(waypoints) < 2 \
            or not np.all(np.isfinite(waypoints)):
        raise ValueError("Expected at least two finite x,y rows.")
    return waypoints


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("csv", nargs="?", help="CSV with x,y waypoint columns")
    parser.add_argument("--no-show", action="store_true", help="save figures without opening them")
    args = parser.parse_args()

    waypoints = load_waypoints(args.csv)
    base = trapezoid_durations(waypoints)
    print("Base segment durations:", base)

    print("\nSearching for the smallest alpha:")
    model = TimeScaledMinSnap(waypoints, base, limits_at="samples")
    alpha, coeffs = find_smallest_alpha(model)
    durations = alpha * base
    print(f"\nSmallest feasible alpha: {alpha}")
    print("Segment durations:", durations)
    print("Arrival times:", np.r_[0.0, np.cumsum(durations)])
    print_report("Limits at samples", coeffs, durations)

    # Same alpha, same cost; only where the limits are checked differs.
    print("\nSame alpha, limits at the junctions only:")
    junction_coeffs = TimeScaledMinSnap(waypoints, base, limits_at="junctions").solve(alpha)
    results = [("Limits at samples", coeffs)]
    if junction_coeffs is not None:
        print_report("Limits at junctions", junction_coeffs, durations)
        results.insert(0, ("Limits at junctions", junction_coeffs))

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    np.savez(OUT_DIR / "example_solution.npz", waypoints=waypoints, alpha=alpha,
             durations=durations, coefficients=coeffs)
    save_figure(plot_results(waypoints, durations, results), OUT_DIR, "example_results.png")
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
