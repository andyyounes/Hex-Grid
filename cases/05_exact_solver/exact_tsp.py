"""
Case 5: how far are the coverage heuristics from the true optimum?

The coverage path is a closed travelling salesman tour over the free hexagon
centres, with flight distances that go around no-go zones (graph shortest paths).
Here it is solved exactly as an integer linear program (ILP):

    minimise    sum_{i<j} d_ij x_ij
    subject to  sum_j x_ij = 2                      for every hexagon i   (enter once, leave once)
                sum_{i in S, j not in S} x_ij >= 2  for every subset S    (no separate loops)
                x_ij in {0, 1}

The subtour constraints are added only when a solution breaks them
(Dantzig, Fulkerson and Johnson 1954). Small windows of both fields are solved
to proven optimality. For the full fields, the LP relaxation with subtour cuts
(the Held-Karp bound) gives a proven lower bound, and the ILP on the shortest
candidate legs gives the best tour it can find in the time limit.

Run from the repository root:  python cases/05_exact_solver/exact_tsp.py
"""
import json
import os
import sys
import time

import networkx as nx
import numpy as np
import highspy

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, ROOT)
import hex_path_planning as hp  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
FIELDS = [("Test field", "01_test_field"), ("Real field", "02_real_field")]


# --------------------------------------------------------------------------- data

def load_field(case):
    with open(os.path.join(ROOT, "cases", case, "results.json")) as f:
        data = json.load(f)
    hp.radius = data["params"]["radius"]
    hp.field_size = data["params"]["field_size"]
    x = np.array(data["nodes"]["x"])
    y = np.array(data["nodes"]["y"])
    adj = [dict() for _ in range(len(x))]
    for u, v in data["edges"]:
        w = float(np.hypot(x[u] - x[v], y[u] - y[v]))
        adj[u][v] = w
        adj[v][u] = w
    return data, x, y, adj


def distances(adj, x, y, nodes):
    """Graph distances; a straight line only where no detour exists (same rule as the planner)."""
    dist, _ = hp.all_pairs_shortest(adj, nodes)
    xs, ys = x[nodes], y[nodes]
    fly = np.isinf(dist)
    dist[fly] = np.hypot(xs[:, None] - xs[None, :], ys[:, None] - ys[None, :])[fly]
    return dist


def heuristic(dist, x, y, rotation, start=0):
    """The planner's own method: NN and lawnmower starts, each improved by 2-opt + Or-opt."""
    t0 = time.perf_counter()
    nodes = list(range(len(dist)))
    nn = hp.improve_tour(hp.solve_tsp_nearest_neighbor(dist, start), dist)
    bou = hp.improve_tour(hp.boustrophedon_order(nodes, x, y, rotation, start), dist)
    best = min((nn, bou), key=lambda o: hp.calculate_total_distance(o, dist))
    return best, hp.calculate_total_distance(best, dist), time.perf_counter() - t0


# --------------------------------------------------------------------------- ILP

def components(n, edges):
    g = nx.Graph()
    g.add_nodes_from(range(n))
    g.add_edges_from(edges)
    return [list(c) for c in nx.connected_components(g)]


def solve_tsp(dist, candidate=None, integer=True, time_limit=600, warm=None):
    """
    DFJ formulation with lazy subtour cuts, solved with HiGHS.
    candidate: list of (i, j) legs allowed (all pairs if None).
    integer=False solves the LP relaxation (Held-Karp bound) with min-cut separation.
    Returns (value, edges, status, seconds, cuts).
    """
    n = len(dist)
    pairs = candidate if candidate is not None else [(i, j) for i in range(n) for j in range(i + 1, n)]
    m = len(pairs)
    ei = np.array([p[0] for p in pairs])
    ej = np.array([p[1] for p in pairs])
    h = highspy.Highs()
    h.setOptionValue("output_flag", False)
    inf = highspy.kHighsInf
    h.addVars(m, np.zeros(m), np.ones(m))
    h.changeColsCost(m, np.arange(m, dtype=np.int32), dist[ei, ej].astype(float))
    if integer:
        h.changeColsIntegrality(m, np.arange(m, dtype=np.int32),
                                np.array([highspy.HighsVarType.kInteger] * m))
    inc = [[] for _ in range(n)]
    for k, (i, j) in enumerate(pairs):
        inc[i].append(k)
        inc[j].append(k)
    for i in range(n):
        idx = np.array(inc[i], dtype=np.int32)
        h.addRow(2.0, 2.0, len(idx), idx, np.ones(len(idx)))
    if warm is not None and integer:
        tour_edges = {tuple(sorted((a, b))) for a, b in zip(warm, warm[1:] + warm[:1])}
        sol = highspy.HighsSolution()
        sol.col_value = [1.0 if p in tour_edges else 0.0 for p in pairs]
        sol.value_valid = True
        h.setSolution(sol)

    t0 = time.perf_counter()
    cuts = 0
    status = "Optimal"
    vals = np.zeros(m)
    while True:
        left = max(1.0, time_limit - (time.perf_counter() - t0))
        h.setOptionValue("time_limit", float(left))
        h.run()
        ms = h.getModelStatus()
        if ms != highspy.HighsModelStatus.kOptimal:
            status = "Time limit" if ms == highspy.HighsModelStatus.kTimeLimit else str(ms)
            vals = np.array(h.getSolution().col_value)
            break
        vals = np.array(h.getSolution().col_value)
        used = [pairs[k] for k in np.flatnonzero(vals > 1e-6)]
        if integer:
            comps = components(n, [pairs[k] for k in np.flatnonzero(vals > 0.5)])
            if len(comps) == 1:
                break
            new = comps
        else:
            comps = components(n, used)
            if len(comps) > 1:
                new = comps
            else:
                g = nx.Graph()
                for k in np.flatnonzero(vals > 1e-6):
                    g.add_edge(int(ei[k]), int(ej[k]), weight=float(vals[k]))
                cut, (s1, _) = nx.stoer_wagner(g)
                if cut >= 2 - 1e-6:
                    break
                new = [list(s1)]
        for s in new:
            inside = np.zeros(n, dtype=bool)
            inside[list(s)] = True
            idx = np.flatnonzero(inside[ei] != inside[ej]).astype(np.int32)
            h.addRow(2.0, inf, len(idx), idx, np.ones(len(idx)))
            cuts += 1
        if time.perf_counter() - t0 > time_limit:
            status = "Time limit"
            break
    value = float(np.dot(vals, dist[ei, ej]))
    edges = [pairs[k] for k in np.flatnonzero(vals > 0.5)]
    return value, edges, status, time.perf_counter() - t0, cuts


def candidate_legs(dist, k=10, tour=None):
    """The k shortest legs from each hexagon, plus the legs of a known tour."""
    n = len(dist)
    cand = set()
    for i in range(n):
        for j in np.argsort(dist[i])[1:k + 1]:
            cand.add(tuple(sorted((i, int(j)))))
    if tour is not None:
        for a, b in zip(tour, tour[1:] + tour[:1]):
            cand.add(tuple(sorted((a, b))))
    return sorted(cand)


# --------------------------------------------------------------------------- windows

def window(adj, x, y, cx, cy, half):
    """Hexagons inside a square window, largest connected part, with their own sub-graph."""
    inside = [i for i in range(len(x)) if abs(x[i] - cx) <= half and abs(y[i] - cy) <= half]
    keep = set(inside)
    sub = {i: {j: w for j, w in adj[i].items() if j in keep} for i in inside}
    g = nx.Graph()
    g.add_nodes_from(inside)
    g.add_edges_from((i, j) for i in inside for j in sub[i])
    comp = max(nx.connected_components(g), key=len)
    nodes = sorted(comp)
    index = {n: k for k, n in enumerate(nodes)}
    local = [dict() for _ in nodes]
    for n in nodes:
        for m, w in sub[n].items():
            if m in index:
                local[index[n]][index[m]] = w
    return nodes, local


def run():
    out = {}
    for label, case in FIELDS:
        data, x, y, adj = load_field(case)
        rot = data["params"]["rotation"]
        r = hp.radius
        print(f"\n===== {label} ({len(x)} hexagons, radius {r}) =====")
        res = {"windows": []}

        # 1. windows of growing size, solved to proven optimality
        cx, cy = float(np.median(x)), float(np.median(y))
        for half in (3, 4.5, 6, 7.5, 9):
            nodes, local = window(adj, x, y, cx, cy, half * r)
            lx, ly = x[nodes], y[nodes]
            dist = distances(local, lx, ly, list(range(len(nodes))))
            tour, h_len, h_t = heuristic(dist, lx, ly, rot)
            lb = len(nodes) * np.sqrt(3) * r
            opt, _, status, t, cuts = solve_tsp(dist, time_limit=300, warm=tour)
            gap = 100 * (h_len - opt) / opt
            res["windows"].append({"hexagons": len(nodes), "heuristic": h_len, "optimal": opt,
                                   "status": status, "lower_bound": lb, "gap_percent": gap,
                                   "heuristic_s": h_t, "ilp_s": t, "cuts": cuts})
            print(f"  window {len(nodes):3d} hexagons: heuristic {h_len:8.2f}  ILP {opt:8.2f} ({status}, {t:5.1f} s, "
                  f"{cuts} cuts)  gap {gap:5.2f}%  (simple bound {lb:.1f})")

        # 2. full field: Held-Karp bound on all legs, ILP on candidate legs
        nodes = list(range(len(x)))
        dist = distances(adj, x, y, nodes)
        tour, h_len, h_t = heuristic(dist, x, y, rot)
        lb = len(nodes) * np.sqrt(3) * r
        hk, _, hk_status, hk_t, hk_cuts = solve_tsp(dist, integer=False, time_limit=900)
        cand = candidate_legs(dist, k=10, tour=tour)
        ilp, _, ilp_status, ilp_t, ilp_cuts = solve_tsp(dist, candidate=cand, time_limit=900, warm=tour)
        best_known = min(h_len, ilp) if ilp_status == "Optimal" else h_len
        res["full"] = {"hexagons": len(nodes), "heuristic": h_len, "heuristic_s": h_t, "simple_bound": lb,
                       "held_karp": hk, "held_karp_status": hk_status, "held_karp_s": hk_t,
                       "ilp_candidate": ilp, "ilp_status": ilp_status, "ilp_s": ilp_t, "candidate_legs": len(cand),
                       "gap_to_held_karp_percent": 100 * (h_len - hk) / hk,
                       "gap_to_ilp_percent": 100 * (h_len - ilp) / ilp if ilp else None,
                       "best_known": best_known}
        print(f"  full field: heuristic {h_len:.2f} ({h_t:.1f} s) | simple bound {lb:.2f} | "
              f"Held-Karp bound {hk:.2f} ({hk_status}, {hk_t:.0f} s, {hk_cuts} cuts) | "
              f"ILP on {len(cand)} candidate legs {ilp:.2f} ({ilp_status}, {ilp_t:.0f} s)")
        print(f"  heuristic is within {100 * (h_len - hk) / hk:.2f}% of the proven bound")
        out[label] = res

    with open(os.path.join(HERE, "results.json"), "w") as f:
        json.dump(out, f, indent=1)
    return out


if __name__ == "__main__":
    run()
