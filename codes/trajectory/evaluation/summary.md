# QP vs SOCP (SOCP smallest alpha, nominal timing)

Limits: speed 0.5 m/s, acceleration 0.2 m/s². Peaks are exact maxima over the whole curve.

| case | method | alpha | total_time_s | snap_cost | peak_speed | speed_over_pct | peak_accel | accel_over_pct | peak_abs_ax | peak_abs_ay | blocked_samples | blocked_pct |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| path_figure9 | QP |  | 65.36 | 0.02337 | 0.3565 | 0.0 | 0.1173 | 0.0 | 0.1173 | 0.0585 | 52 | 4.72 |
| path_figure9 | SOCP | 0.7578 | 49.53 | 0.2909 | 0.4806 | 0.0 | 0.2007 | 0.35 | 0.2007 | 0.1019 | 57 | 5.18 |
| path_rrt_star | QP |  | 61.45 | 0.01534 | 0.355 | 0.0 | 0.1067 | 0.0 | 0.1057 | 0.0806 | 0 | 0.0 |
| path_rrt_star | SOCP | 0.7236 | 44.47 | 0.2464 | 0.4986 | 0.0 | 0.2007 | 0.35 | 0.1987 | 0.1538 | 0 | 0.0 |
| slam_A_south_west_room | QP |  | 49.99 | 46.2 | 0.3426 | 0.0 | 0.5047 | 152.37 | 0.4922 | 0.4097 | 0 | 0.0 |
| slam_A_south_west_room | SOCP | 1.5703 | 78.49 | 3.224 | 0.2272 | 0.0 | 0.2007 | 0.36 | 0.1958 | 0.1661 | 0 | 0.0 |
| slam_B_middle_room | QP |  | 58.8 | 158.9 | 0.3682 | 0.0 | 0.659 | 229.51 | 0.6309 | 0.4089 | 0 | 0.0 |
| slam_B_middle_room | SOCP | 1.7969 | 105.65 | 3.036 | 0.2069 | 0.0 | 0.2007 | 0.34 | 0.1918 | 0.1266 | 0 | 0.0 |
| slam_C_south_east_room | QP |  | 49.98 | 50.18 | 0.3806 | 0.0 | 0.514 | 156.98 | 0.3857 | 0.4739 | 0 | 0.0 |
| slam_C_south_east_room | SOCP | 1.584 | 79.16 | 2.838 | 0.2371 | 0.0 | 0.2007 | 0.34 | 0.151 | 0.1885 | 0 | 0.0 |
