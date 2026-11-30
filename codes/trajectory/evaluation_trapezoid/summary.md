# QP vs SOCP

Limits: speed 0.5 m/s, acceleration 0.2 m/s². Peaks are exact maxima over the whole curve.

| case | method | alpha | total_time_s | snap_cost | peak_speed | speed_over_pct | peak_accel | accel_over_pct | peak_abs_ax | peak_abs_ay | blocked_samples | blocked_pct |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| path_figure9 | QP |  | 65.36 | 0.02337 | 0.3565 | 0.0 | 0.1173 | 0.0 | 0.1173 | 0.0585 | 52 | 4.72 |
| path_figure9 | SOCP | 0.8691 | 46.48 | 0.2485 | 0.5 | 0.01 | 0.2008 | 0.38 | 0.1943 | 0.1375 | 35 | 3.18 |
| path_rrt_star | QP |  | 61.57 | 0.01993 | 0.3576 | 0.0 | 0.1147 | 0.0 | 0.1138 | 0.0863 | 0 | 0.0 |
| path_rrt_star | SOCP | 0.8545 | 42.34 | 0.2945 | 0.5002 | 0.04 | 0.2007 | 0.34 | 0.1991 | 0.1829 | 0 | 0.0 |
| slam_A_south_west_room | QP |  | 49.99 | 46.2 | 0.3426 | 0.0 | 0.5047 | 152.37 | 0.4922 | 0.4097 | 0 | 0.0 |
| slam_A_south_west_room | SOCP | 0.8574 | 80.15 | 2.912 | 0.2441 | 0.0 | 0.2007 | 0.37 | 0.1959 | 0.1931 | 0 | 0.0 |
| slam_B_middle_room | QP |  | 58.8 | 158.9 | 0.3682 | 0.0 | 0.659 | 229.51 | 0.6309 | 0.4089 | 0 | 0.0 |
| slam_B_middle_room | SOCP | 0.8574 | 98.21 | 3.359 | 0.2441 | 0.0 | 0.2007 | 0.37 | 0.1901 | 0.193 | 0 | 0.0 |
| slam_C_south_east_room | QP |  | 49.98 | 50.18 | 0.3806 | 0.0 | 0.514 | 156.98 | 0.3857 | 0.4739 | 0 | 0.0 |
| slam_C_south_east_room | SOCP | 0.8525 | 83.4 | 3.074 | 0.2334 | 0.0 | 0.2007 | 0.36 | 0.1503 | 0.1895 | 0 | 0.0 |
