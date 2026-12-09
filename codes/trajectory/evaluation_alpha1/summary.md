# QP vs SOCP (SOCP alpha = 1, nominal timing)

Limits: speed 0.5 m/s, acceleration 0.2 m/s². Peaks are exact maxima over the whole curve.

| case | method | alpha | total_time_s | snap_cost | peak_speed | speed_over_pct | peak_accel | accel_over_pct | peak_abs_ax | peak_abs_ay | blocked_samples | blocked_pct |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| path_figure9 | QP |  | 65.36 | 0.02337 | 0.3565 | 0.0 | 0.1173 | 0.0 | 0.1173 | 0.0585 | 52 | 4.72 |
| path_figure9 | SOCP | 1.0 | 65.36 | 0.02337 | 0.3565 | 0.0 | 0.1173 | 0.0 | 0.1173 | 0.0585 | 52 | 4.72 |
| path_rrt_star | QP |  | 61.45 | 0.01534 | 0.355 | 0.0 | 0.1067 | 0.0 | 0.1057 | 0.0806 | 0 | 0.0 |
| path_rrt_star | SOCP | 1.0 | 61.45 | 0.01534 | 0.355 | 0.0 | 0.1067 | 0.0 | 0.1057 | 0.0806 | 0 | 0.0 |
| slam_A_south_west_room | QP |  | 49.99 | 46.2 | 0.3426 | 0.0 | 0.5047 | 152.37 | 0.4922 | 0.4097 | 0 | 0.0 |
| slam_A_south_west_room | SOCP | 1.0 | 49.99 | 46.2 | 0.3426 | 0.0 | 0.5047 | 152.37 | 0.4922 | 0.4097 | 0 | 0.0 |
| slam_B_middle_room | QP |  | 58.8 | 158.9 | 0.3682 | 0.0 | 0.659 | 229.51 | 0.6309 | 0.4089 | 0 | 0.0 |
| slam_B_middle_room | SOCP | 1.0 | 58.8 | 109.9 | 0.3682 | 0.0 | 0.659 | 229.51 | 0.6309 | 0.4089 | 0 | 0.0 |
| slam_C_south_east_room | QP |  | 49.98 | 50.18 | 0.3806 | 0.0 | 0.514 | 156.98 | 0.3857 | 0.4739 | 0 | 0.0 |
| slam_C_south_east_room | SOCP | 1.0 | 49.98 | 50.18 | 0.3806 | 0.0 | 0.514 | 156.98 | 0.3857 | 0.4739 | 0 | 0.0 |
