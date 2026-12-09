"""Why the QP goes over the limit: acceleration checked only at the waypoints, per axis.
House, Diagonal A* route to goal B, QP with OSQP defaults. Run: python explain_over_limit.py"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
D = os.path.join(os.path.dirname(HERE), "osqp", "osqp_1e-3_4000", "house", "diagonal")
tr = np.loadtxt(os.path.join(D, "B_middle_room_trajectory.csv"), delimiter=",", skiprows=1)
wp = np.loadtxt(os.path.join(D, "B_middle_room_waypoints.csv"), delimiter=",", skiprows=1)
t, ax_, ay_ = tr[:, 0], tr[:, 5], tr[:, 6]
a = np.hypot(ax_, ay_)
# waypoint times: the trajectory passes each waypoint; find the sample closest to each
tw = np.array([t[np.argmin(np.hypot(tr[:, 1] - x, tr[:, 2] - y))] for x, y in wp])
RED, INK, BLUE, GREEN = "#d03b3b", "#1f2a30", "#1f6fd1", "#12a37a"
LIM = 0.2
plt.rcParams.update({"font.size": 14, "axes.spines.top": False, "axes.spines.right": False})
fig, (m, p) = plt.subplots(1, 2, figsize=(13.33, 7.5), gridspec_kw=dict(width_ratios=[1, 1.9], left=.05,
                           right=.98, top=.80, bottom=.11, wspace=.18))
win = (t >= 0) & (t <= 9)
pos = tr[:, 1:3]
m.plot(*pos[win].T, color=INK, lw=2.5, label="trajectory")
wwin = tw <= 9
m.scatter(*wp[wwin].T, s=70, color=GREEN, zorder=5, label="waypoints (0.2 m apart)")
over = win & (a > LIM)
m.scatter(*pos[over].T, s=10, color=RED, zorder=4, label="‖a‖ over 0.2 here")
m.set_aspect("equal"); m.set(xlabel="x (m)", ylabel="y (m)"); m.legend(loc="upper center", bbox_to_anchor=(.5, -.18), frameon=False, fontsize=12)
m.set_title("first 9 s of the route", loc="left", fontweight="bold")

p.plot(t[win], a[win], color=INK, lw=2.5, label="‖a‖ (what the robot feels)")
p.plot(t[win], np.abs(ax_[win]), color=BLUE, lw=1.3, ls="--", label="|ax|")
p.plot(t[win], np.abs(ay_[win]), color="#e8710a", lw=1.3, ls="--", label="|ay|")
p.fill_between(t[win], LIM, a[win], where=a[win] > LIM, color=RED, alpha=.3, lw=0)
p.axhline(LIM, color=RED, ls="--", lw=2)
p.text(9, LIM, "limit 0.2 ", color=RED, ha="right", va="bottom", fontweight="bold")
for x in tw[wwin]:
    p.axvline(x, color=GREEN, lw=1, alpha=.5)
k = np.searchsorted(t, tw[wwin])
p.scatter(tw[wwin], np.maximum(np.abs(ax_[k]), np.abs(ay_[k])), color=GREEN, s=60, zorder=5,
          label="what the QP checks: |ax|, |ay| at a waypoint")
p.set(xlim=(0, 9), ylim=(0, a[win].max() * 1.12), xlabel="time (s)", ylabel="acceleration (m/s²)")
p.set_title("acceleration: green lines are the waypoints", loc="left", fontweight="bold")
p.legend(loc="upper right", frameon=False, fontsize=12)
fig.suptitle("Why the QP is over the limit: it only checks at the waypoints", x=.05, ha="left",
             fontsize=20, fontweight="bold", y=.97)
fig.text(.05, .88, "Green dots (the QP's checks) are all ≤ 0.2. Between them nothing is checked, and ‖a‖ rises to "
         f"{a[win].max():.2f} (red).", fontsize=14, color="#6b7780")
fig.savefig(os.path.join(HERE, "why_over_limit.png"), dpi=200, facecolor="white")
print("max |ax|,|ay| at waypoints:", np.maximum(np.abs(ax_[k]), np.abs(ay_[k])).max().round(3),
      " max ||a|| between:", a[win].max().round(3))
