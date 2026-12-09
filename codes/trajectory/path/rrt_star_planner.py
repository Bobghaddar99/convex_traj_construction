"""The paper's Figure 9 map and the two waypoint planners: the paper's grid A* and RRT*.

Obstacles are modelled as discs of radius OBS_RADIUS at the cell centres. The paper
draws them as round dots; if every obstacle filled its whole 1 m cell, the Fig. 9 map
would have no route at all (the paper's path squeezes between cells that touch at a
corner).
"""
import heapq
import math
import time

import numpy as np

SIZE = 10.0                       # map is SIZE x SIZE metres
START = np.array([0.5, 0.5])
GOAL = np.array([8.5, 8.5])
OBS_RADIUS = 0.25                 # change with set_obstacle_radius()

# Obstacle cell centres of the paper's Fig. 9 (one obstacle per 1 m x 1 m cell).
OBSTACLES = np.array([(3.5, 9.5), (5.5, 9.5),
                      (2.5, 8.5), (9.5, 8.5),
                      (3.5, 7.5), (5.5, 7.5), (6.5, 7.5), (7.5, 7.5), (8.5, 7.5),
                      (4.5, 6.5), (6.5, 6.5),
                      (1.5, 5.5), (5.5, 5.5), (7.5, 5.5),
                      (0.5, 4.5), (1.5, 4.5), (3.5, 4.5), (8.5, 4.5), (9.5, 4.5),
                      (0.5, 3.5), (2.5, 3.5), (3.5, 3.5), (8.5, 3.5), (9.5, 3.5),
                      (4.5, 2.5), (7.5, 2.5), (9.5, 2.5),
                      (5.5, 1.5),
                      (2.5, 0.5), (4.5, 0.5), (9.5, 0.5)])


def set_obstacle_radius(radius):
    global OBS_RADIUS
    OBS_RADIUS = radius


# --------------------------------------------------------------------------- collision checks
def clearance(points):
    """Distance from each point to the nearest obstacle disc (negative inside one)."""
    points = np.atleast_2d(points)
    d = np.hypot(points[:, None, 0] - OBSTACLES[None, :, 0],
                 points[:, None, 1] - OBSTACLES[None, :, 1])
    return d.min(axis=1) - OBS_RADIUS


def inside_obstacle(points):
    return clearance(points) < 0.0


def point_free(points, margin):
    """True for points inside the map and at least `margin` away from every obstacle."""
    points = np.atleast_2d(points)
    in_map = (points >= margin).all(axis=1) & (points <= SIZE - margin).all(axis=1)
    return in_map & (clearance(points) > margin)


def segment_free(a, b, margin, step=0.02, free=None):
    """Check a straight segment by sampling it every `step` metres.

    free(points, margin) -> bool array; default: this module's Figure 9 map."""
    free = free or point_free
    n = max(2, int(np.ceil(np.linalg.norm(b - a) / step)) + 1)
    points = a + np.linspace(0, 1, n)[:, None] * (b - a)
    return bool(free(points, margin).all())


# --------------------------------------------------------------------------- paper A* (Eqs. 6-9)
def astar_paper(p_tie=0.001):
    """8-connected grid A* with the diagonal heuristic h' = (1 + p) h.

    Diagonal moves between two obstacles are allowed (the paper's Fig. 9 path needs this).
    Returns waypoints at cell centres, planning time (s) and number of expanded cells.
    """
    occupied = np.zeros((10, 10), bool)
    for cx, cy in OBSTACLES:
        occupied[int(cx), int(cy)] = True          # indexed [x][y]
    start, goal = (0, 0), (8, 8)
    STRAIGHT, DIAGONAL = 1.0, math.sqrt(2)

    def heuristic(cell):
        dx, dy = abs(cell[0] - goal[0]), abs(cell[1] - goal[1])
        return (1 + p_tie) * (STRAIGHT * (dx + dy) + (DIAGONAL - 2 * STRAIGHT) * min(dx, dy))

    t0 = time.perf_counter()
    open_heap = [(heuristic(start), 0.0, start)]
    best_cost, parent, closed = {start: 0.0}, {start: None}, set()
    while open_heap:
        _, cost, cell = heapq.heappop(open_heap)
        if cell in closed:
            continue
        closed.add(cell)
        if cell == goal:
            break
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == dy == 0:
                    continue
                nb = (cell[0] + dx, cell[1] + dy)
                if not (0 <= nb[0] < 10 and 0 <= nb[1] < 10) or occupied[nb]:
                    continue
                new_cost = cost + (DIAGONAL if dx and dy else STRAIGHT)
                if new_cost < best_cost.get(nb, math.inf):
                    best_cost[nb], parent[nb] = new_cost, cell
                    heapq.heappush(open_heap, (new_cost + heuristic(nb), new_cost, nb))

    path, cell = [], goal
    while cell is not None:
        path.append(cell)
        cell = parent[cell]
    waypoints = np.array(path[::-1], float) + 0.5
    return waypoints, time.perf_counter() - t0, len(closed)


# --------------------------------------------------------------------------- RRT*
def rrt_star(rng, margin, iters=4000, eta=0.5, goal_bias=0.1, goal_tol=0.5,
             start=None, goal=None, bounds=None, free=None):
    """RRT* from START to GOAL in continuous space.

    start, goal, bounds ((xmin, ymin), (xmax, ymax)) and free(points, margin) default to
    the Figure 9 map; pass them to plan on another map.

    eta        maximum step length (m)
    goal_bias  probability of sampling the goal itself
    goal_tol   a node this close to the goal (with a free line to it) can finish the path

    Returns (path or None, tree nodes, parent indices, planning time in s).
    """
    START_, GOAL_ = (START if start is None else np.asarray(start, float)), \
                    (GOAL if goal is None else np.asarray(goal, float))
    lo, hi = (np.zeros(2), np.full(2, SIZE)) if bounds is None else map(np.asarray, bounds)
    free = free or point_free
    t0 = time.perf_counter()
    nodes, parent, cost = [START_.copy()], [-1], [0.0]
    best_goal, best_cost = -1, math.inf

    for _ in range(iters):
        # 1. Sample a point and steer from the nearest node towards it.
        q = GOAL_.copy() if rng.random() < goal_bias else rng.uniform(lo, hi)
        P = np.array(nodes)
        nearest = int(np.linalg.norm(P - q, axis=1).argmin())
        step = q - P[nearest]
        length = np.linalg.norm(step)
        q_new = q if length <= eta else P[nearest] + eta * step / length
        if not free(np.atleast_2d(q_new), margin)[0] or not segment_free(P[nearest], q_new, margin, free=free):
            continue

        # 2. Choose the cheapest parent among the nearby nodes.
        n = len(nodes)
        radius = min(2.0, 6.0 * math.sqrt(math.log(n + 1) / (n + 1)))
        dist = np.linalg.norm(P - q_new, axis=1)
        near = np.nonzero(dist <= max(radius, eta))[0]
        best_parent, new_cost = nearest, cost[nearest] + np.linalg.norm(P[nearest] - q_new)
        for j in near:
            c = cost[j] + dist[j]
            if c < new_cost and segment_free(P[j], q_new, margin, free=free):
                best_parent, new_cost = j, c
        nodes.append(q_new)
        parent.append(best_parent)
        cost.append(new_cost)
        new = len(nodes) - 1

        # 3. Rewire: nearby nodes that are cheaper to reach through the new node.
        for j in near:
            c = new_cost + dist[j]
            if c + 1e-12 < cost[j] and segment_free(q_new, P[j], margin, free=free):
                decrease = cost[j] - c
                parent[j] = new
                cost[j] = c
                stack = [j]                         # pass the saving on to the whole subtree
                while stack:
                    u = stack.pop()
                    for v in (k for k, pk in enumerate(parent) if pk == u):
                        cost[v] -= decrease
                        stack.append(v)

        # 4. Try to finish the path at the goal.
        to_goal = np.linalg.norm(q_new - GOAL_)
        if to_goal <= goal_tol and segment_free(q_new, GOAL_, margin, free=free) and new_cost + to_goal < best_cost:
            best_goal, best_cost = new, new_cost + to_goal
        elif best_goal >= 0:
            best_cost = cost[best_goal] + np.linalg.norm(nodes[best_goal] - GOAL_)

    plan_time = time.perf_counter() - t0
    if best_goal < 0:
        return None, nodes, parent, plan_time
    path, u = [GOAL_.copy()], best_goal
    while u != -1:
        path.append(nodes[u])
        u = parent[u]
    return np.array(path[::-1]), nodes, parent, plan_time


def shortcut(path, margin, free=None):
    """Greedy shortcut: from each kept point jump to the farthest point it can see directly."""
    out, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not segment_free(path[i], path[j], margin, free=free):
            j -= 1
        out.append(path[j])
        i = j
    return np.array(out)


def resample(path, max_seg):
    """Split long straight segments evenly so none is longer than max_seg (like A* spacing)."""
    out = [path[0]]
    for a, b in zip(path[:-1], path[1:]):
        k = max(1, int(np.ceil(np.linalg.norm(b - a) / max_seg)))
        for i in range(1, k + 1):
            out.append(a + (b - a) * i / k)
    return np.array(out)
