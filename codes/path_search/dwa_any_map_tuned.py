"""dwa_any_map.py with the TUNED DWA weights.

Same maps, searches (Dijkstra, Euclidean, Manhattan, Diagonal A*, RRT*), DWA, checks and
figures as dwa_any_map.py; only two defaults differ:
    weights  tuned: results/dwa_pure_tuned/eval_param.json, chosen by dwa_tune_pure.py
             ([0.1, 0.05, 0.01, 2.0] if that file is missing); the Table 3 limits are unchanged
    output   results/dwa_any_map_tuned/<map name>/
Every option of dwa_any_map.py works here too (see python dwa_any_map.py --help).

Run:
    python dwa_any_map_tuned.py results/grid_map_1.txt
    python dwa_any_map_tuned.py paper_maps.json --key 2 --diagonal always
"""
import dwa_any_map

dwa_any_map.DEFAULT_WEIGHTS = "tuned"
dwa_any_map.OUT_NAME = "dwa_any_map_tuned"

if __name__ == "__main__":
    dwa_any_map.main()
