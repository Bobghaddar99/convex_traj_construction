# convex_traj_construction

Replication and extension of **OTPWR** (Luo et al., *Machines* 2024, 12, 668,
`machines-12-00668-2.pdf`): Diagonal A* path search, DWA tracking, and a
minimum-snap convex trajectory.

## Layout

```
codes/
├── path_search/            A* and DWA: replicating the paper's Sections 5.1 and 5.2
│   ├── results/            figures and CSVs written by these scripts
│   ├── matlab/             original MATLAB/Octave DWA, used to check the Python port
│   └── third_party/        PythonRobotics and MATLABRobotics DWA, vendored unmodified
├── trajectory/             convex trajectory optimization (QP / SOCP)
│   ├── common.py           shared polynomial, snap-cost, QP and plotting helpers
│   ├── adaptive_time.py    shortest-time SOCP (used by path/ and slam/)
│   ├── compare.py          QP vs SOCP on every map -> evaluation/
│   ├── evaluation/         comparison figures and tables
│   ├── path/               paper's Figure 9 map: minimum-snap QP, adaptive-time SOCP, RRT* + QP / SOCP
│   │   └── results/        minimum_snap_paper/, adaptive_time/, rrt_star/, rrt_star_only/, rrt_star_socp/
│   └── slam/               TurtleBot3 house SLAM map: minimum-snap QP and adaptive-time SOCP
│       └── results/        minimum_snap_slam/, adaptive_time/
└── turtlebot3_house_slam/  ROS 2 + Gazebo: SLAM map of the TurtleBot3 house and Nav2 trials
report/                     LaTeX report
```

## Setup

```bash
pip install -r requirements.txt
```

Scripts can be run from any folder. `--help` prints each script's description.

## trajectory/

| Script | What it does |
|---|---|
| `adaptive_time.py` | Shortest-time minimum-snap: an SOCP with true speed/acceleration limits, plus bisection on a time-scale factor α. Run alone it solves a small example (`path/results/adaptive_time/example_*`) |
| `path/minimum_snap_paper.py` | The paper's minimum-snap QP on its Figure 9 map and A* waypoints |
| `path/adaptive_time_paper.py` | The adaptive-time SOCP on the same Figure 9 waypoints (`path/results/adaptive_time/`) |
| `path/rrt_star_qp.py` | **Extension:** RRT* waypoints instead of grid A*, then the same QP, with collision-aware refinement. Compared with A* + QP over 20 random seeds (`path/results/rrt_star/`). With `--rrt-only` it saves only the best RRT* run (`path/results/rrt_star_only/`). Uses `rrt_star_planner.py` (map, A*, RRT*) and `rrt_star_plots.py` |
| `path/rrt_star_socp.py` | RRT* waypoints smoothed by both the QP and the SOCP for 20 seeds, with the paper's A* as reference. Writes tables, per-seed CSV and figures to `path/results/rrt_star_socp/`, and the best seed's waypoints for `compare.py` |
| `slam/minimum_snap_slam.py` | The paper's QP on the house SLAM map (`slam/results/minimum_snap_slam/`), `--route` as below |
| `slam/adaptive_time_slam.py` | The adaptive-time SOCP on the house SLAM map (`slam/results/adaptive_time/`): `--route A_south_west_room` / `B_middle_room` / `C_south_east_room`, `--v-max`, `--a-max`, and `--alpha` to fix α instead of searching for the smallest |

| `compare.py` | Runs the QP and the SOCP on all five cases (Figure 9 with A* and with RRT* waypoints, three SLAM routes) and judges both by the same rules (exact peak speed and acceleration, samples outside free space). Writes `evaluation/summary.csv`, `summary.md`, `overview.png`, and `paths.png` + `profiles.png` per case |

Each script writes into the `results/` folder next to it. Add `--no-show` to save the figures without opening windows
(`rrt_star_qp.py` never opens them).

## path_search/

| Script | What it does |
|---|---|
| `replicate_5_1.py` | Section 5.1: compares four path searches on random grid maps |
| `paper_maps.py` | The same searches on the paper's own Grid Maps 1 and 2 (Tables 1 and 2) |
| `diagonal_astar.py` | Diagonal-distance A* and the effect of the tie-break `p` |
| `dwa_matlab_port.py` | Line-by-line Python port of the MATLAB DWA sample, the baseline DWA |
| `compare_dwa_port.py` | Checks the port against the MATLAB code run in Octave |
| `plot_dwa_fig9.py` | Plots a DWA run on the Figure 9 map in the paper's layout |
| `dwa_paper_maps.py` | Section 5.2: DWA follows the A* path on Grid Maps 1 and 2 |
| `dwa_random_maps.py` | Diagonal A* + DWA on random maps; writes the waypoint CSVs |
| `dwa_tune_pure.py` | Tunes DWA parameters only, with no change to the algorithm |
| `dwa_improved.py`, `dwa_tune_compare.py` | Improved DWA variant and its comparison with the baseline |
| `plot_velocity_acceleration.py` | Velocity and acceleration plots from saved DWA runs |

Map data: `fig9_map.json` (Figure 9) and `paper_maps.json` (Grid Maps 1 and 2).

## turtlebot3_house_slam/

ROS 2 package. It needs ROS 2, Gazebo and TurtleBot3.

- `launch/`, `config/`, `worlds/`, `models/`: the simulation and SLAM setup
- `maps/`: the saved SLAM map
- `tools/`: mapping route, map grading and photos
- `nav2/`: Nav2/DWB trials, plus `diagonal_astar/` routes used by `trajectory/slam/`
- `slam_results/README.md`: results and figures
