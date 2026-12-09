"""Shared building blocks for the minimum-snap trajectory scripts.

Every path segment is a 5th-order polynomial in each axis:

    p(t) = c0 + c1*t + c2*t^2 + c3*t^3 + c4*t^4 + c5*t^5

One segment is stored as a 6 x 2 coefficient array (column 0 = x, column 1 = y),
and a whole trajectory as an array of shape (segments, 6, 2).
"""
import math
from pathlib import Path

import cvxpy as cp
import matplotlib.pyplot as plt
import numpy as np

RESULTS_DIR = Path(__file__).resolve().parent / "results"
N_COEFFS = 6          # 5th-order polynomial
SNAP = 4              # snap is the 4th derivative of position


# --------------------------------------------------------------------------- polynomials
def basis(t, order=0):
    """Row vector r so that r @ coeffs is the `order`-th derivative at time t."""
    return np.array([
        math.factorial(k) / math.factorial(k - order) * t ** (k - order) if k >= order else 0.0
        for k in range(N_COEFFS)
    ])


def snap_cost_matrix(T=1.0):
    """Matrix Q with  c @ Q @ c = integral from 0 to T of (4th derivative)^2 dt."""
    Q = np.zeros((N_COEFFS, N_COEFFS))
    for k in range(SNAP, N_COEFFS):
        for j in range(SNAP, N_COEFFS):
            power = k + j - 2 * SNAP + 1
            factor_k = math.factorial(k) / math.factorial(k - SNAP)
            factor_j = math.factorial(j) / math.factorial(j - SNAP)
            Q[k, j] = factor_k * factor_j * T ** power / power
    return Q


def constant_speed_timing(waypoints, speed):
    """Segment durations when every segment is driven at the same speed."""
    if speed <= 0:
        raise ValueError("Speed must be positive.")
    lengths = np.linalg.norm(np.diff(waypoints, axis=0), axis=1)
    return lengths / speed


# --------------------------------------------------------------------------- the QP
def solve_min_snap(waypoints, durations, v_max, a_max, continuity=3,
                   solver=cp.CLARABEL, accept_limit=False, **solver_options):
    """Minimum-snap QP of the OTPWR paper (Luo et al. 2024, Eqs. 10-32).

    Each segment i uses its own local time t in [0, durations[i]].

    minimize    sum of integrated squared snap over all segments
    subject to  segment i starts at waypoint i and ends at waypoint i+1
                derivatives 1..continuity are continuous at every junction
                    (3 = velocity, acceleration and jerk; 2 = velocity and acceleration)
                velocity and acceleration are zero at the start and the goal
                |vx|, |vy| <= v_max and |ax|, |ay| <= a_max at every junction

    Returns the coefficients, shape (segments, 6, 2), and the solved cvxpy problem.
    """
    n = len(durations)
    C = [cp.Variable((N_COEFFS, 2), name=f"segment_{i}") for i in range(n)]
    constraints = []

    # Pass through the waypoints.
    for i, T in enumerate(durations):
        constraints += [basis(0.0) @ C[i] == waypoints[i],
                        basis(T) @ C[i] == waypoints[i + 1]]

    # Smooth junctions: the first `continuity` derivatives match.
    for i in range(n - 1):
        for order in range(1, continuity + 1):
            constraints.append(basis(durations[i], order) @ C[i] == basis(0.0, order) @ C[i + 1])

    # Start and stop at rest.
    for order in (1, 2):
        constraints += [basis(0.0, order) @ C[0] == 0,
                        basis(durations[-1], order) @ C[-1] == 0]

    # Per-axis limits at the junctions only (as in the paper).
    for i in range(1, n):
        velocity = basis(0.0, 1) @ C[i]
        acceleration = basis(0.0, 2) @ C[i]
        constraints += [velocity <= v_max, velocity >= -v_max,
                        acceleration <= a_max, acceleration >= -a_max]

    cost = 0
    for c, T in zip(C, durations):
        Q = cp.psd_wrap(snap_cost_matrix(T))
        cost += cp.quad_form(c[:, 0], Q) + cp.quad_form(c[:, 1], Q)

    problem = cp.Problem(cp.Minimize(cost), constraints)
    problem.solve(solver=solver, **solver_options)
    # accept_limit: keep the solver's last iterate when it stopped at its step or time cap
    # (used to show what OSQP gives with a given max_iter; off by default)
    ok = (cp.OPTIMAL, cp.OPTIMAL_INACCURATE) + ((cp.USER_LIMIT,) if accept_limit else ())
    if problem.status not in ok or any(c.value is None for c in C):
        raise RuntimeError(f"Solver finished with status {problem.status}.")
    return np.stack([c.value for c in C]), problem


# --------------------------------------------------------------------------- sampling
def sample_trajectory(coeffs, durations, points_per_segment=101, normalized=False):
    """Evaluate the trajectory on a time grid.

    normalized=False: segment i uses local time t in [0, T_i]  (minimum_snap_*.py)
    normalized=True:  segment i uses tau = t / T_i in [0, 1]    (adaptive_time.py)

    Returns times, positions, velocities and accelerations (each N x 2 except times).
    """
    times, pos, vel, acc = [], [], [], []
    start = 0.0
    for i, (c, T) in enumerate(zip(coeffs, durations)):
        s = np.linspace(0.0, 1.0, points_per_segment)
        if i > 0:
            s = s[1:]                       # the junction is already the last point of segment i-1
        local = s if normalized else s * T
        scale = T if normalized else 1.0    # d/dt = (1/T) d/dtau for normalized time

        times.append(start + s * T)
        pos.append(np.array([basis(x) for x in local]) @ c)
        vel.append(np.array([basis(x, 1) for x in local]) @ c / scale)
        acc.append(np.array([basis(x, 2) for x in local]) @ c / scale ** 2)
        start += T
    return np.concatenate(times), np.vstack(pos), np.vstack(vel), np.vstack(acc)


def angular_velocity(velocities, accelerations):
    """Heading rate (vx*ay - vy*ax) / speed^2; NaN where the robot is (almost) stopped."""
    vx, vy = velocities.T
    ax, ay = accelerations.T
    speed2 = vx ** 2 + vy ** 2
    return np.divide(vx * ay - vy * ax, speed2,
                     out=np.full_like(speed2, np.nan), where=speed2 > 1e-12)


# --------------------------------------------------------------------------- reporting
def print_summary(problem, times, velocities, accelerations):
    violation = max(float(np.max(np.abs(c.violation()))) for c in problem.constraints)
    print(f"Solver:              {problem.solver_stats.solver_name} ({problem.status})")
    print(f"Snap cost:           {problem.value:.6e}")
    print(f"Total time:          {times[-1]:.4f} s")
    print(f"Max constraint error: {violation:.2e}")
    print(f"Peak |vx|, |vy|:     {np.round(np.abs(velocities).max(axis=0), 4)} m/s")
    print(f"Peak |ax|, |ay|:     {np.round(np.abs(accelerations).max(axis=0), 4)} m/s^2")


def plot_motion(times, velocities, accelerations, v_max, a_max, title):
    """Four stacked plots: vx/vy, ax/ay, speed and angular velocity."""
    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(8, 9))
    rows = [
        (velocities, ("vx", "vy"), v_max, "Velocity (m/s)"),
        (accelerations, ("ax", "ay"), a_max, "Acceleration (m/s²)"),
    ]
    for ax, (data, labels, limit, ylabel) in zip(axes, rows):
        ax.plot(times, data[:, 0], label=labels[0])
        ax.plot(times, data[:, 1], label=labels[1])
        for sign in (1, -1):
            ax.axhline(sign * limit, color="gray", linestyle="--", linewidth=0.8)
        ax.set_ylabel(ylabel)
        ax.legend()

    axes[2].plot(times, np.linalg.norm(velocities, axis=1), color="tab:blue")
    axes[2].set_ylabel("Speed (m/s)")
    axes[3].plot(times, angular_velocity(velocities, accelerations), color="tab:purple")
    axes[3].set(xlabel="Time (s)", ylabel="Angular vel. (rad/s)")

    for ax in axes:
        ax.grid(alpha=0.3)
    fig.suptitle(title)
    fig.tight_layout()
    return fig


def save_figure(fig, folder, name):
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / name
    fig.savefig(path, dpi=150)
    print(f"Saved {path}")
