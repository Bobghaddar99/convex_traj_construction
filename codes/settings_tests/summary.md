# Solver settings tests

- `1_default`: (defaults)
- `2_qp_clarabel`: --qp-solver clarabel
- `3_socp_strict`: --samples 40 --alpha-tol 1e-4
- `4_loose_fast`: --clarabel-tol 1e-5 --osqp-eps 1e-5 --samples 10

| test | part | runs | mean total time (s) | max peak \|a\| | max over limit | mean solve (ms) | wall time (s) |
|---|---|---|---|---|---|---|---|
| 1_default | path_qp | 5 | 68.57 | 0.1243 | 0.0% | 35 | 3.3 |
| 1_default | path_socp | 5 | 50.95 | 0.2007 | 0.3% | 548 | 5.8 |
| 1_default | house_qp | 15 | 52.43 | 0.9002 | 350.1% | 5800 | 91.0 |
| 1_default | house_socp | 15 | 80.42 | 0.2007 | 0.4% | 2066 | 35.0 |
| 2_qp_clarabel | path_qp | 5 | 68.57 | 0.1243 | 0.0% | 34 | 3.2 |
| 2_qp_clarabel | path_socp | 5 | 50.95 | 0.2007 | 0.3% | 570 | 6.1 |
| 2_qp_clarabel | house_qp | 15 | 52.43 | 0.9002 | 350.1% | 116 | 5.9 |
| 2_qp_clarabel | house_socp | 15 | 80.42 | 0.2007 | 0.4% | 2208 | 37.2 |
| 3_socp_strict | path_qp | 5 | 68.57 | 0.1243 | 0.0% | 34 | 3.3 |
| 3_socp_strict | path_socp | 5 | 51.08 | 0.2002 | 0.1% | 1337 | 10.0 |
| 3_socp_strict | house_qp | 15 | 52.43 | 0.9002 | 350.1% | 6114 | 96.5 |
| 3_socp_strict | house_socp | 15 | 80.50 | 0.2002 | 0.1% | 5745 | 90.5 |
| 4_loose_fast | path_qp | 5 | 68.57 | 0.1243 | 0.0% | 34 | 3.6 |
| 4_loose_fast | path_socp | 5 | 50.68 | 0.2032 | 1.6% | 301 | 5.4 |
| 4_loose_fast | house_qp | 15 | 52.43 | 0.9002 | 350.1% | 116 | 6.0 |
| 4_loose_fast | house_socp | 15 | 79.94 | 0.2033 | 1.7% | 1200 | 22.9 |

mean total time: of the trajectories; max peak |a| / over limit: worst trajectory (limit 0.2 m/s^2); mean solve: per trajectory, including the SOCP's bisection; wall time: the whole script.
