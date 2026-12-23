"""
Case 9: two fences, as in my multi-fence work (test_12).

The two fence shapes and the two circular no-go zones from test_12 are placed on the
test field (moved by +15, +17 so both fit), on top of the field's own segmentation.
Two ways to lay the honeycomb:

  shared grid    : one lattice (one shift and twist) over both fences, chosen for the
                   most hexagons in total, as a single survey grid would be
  separate grids : each fence gets its own best shift and twist

Then one drone covers both fields in one closed tour: inside a fence it goes around
no-go zones (graph distances), between the fences it flies straight.

Run from the repository root:  python cases/09_two_fences/two_fences.py
"""
import json
import os
import sys
import time

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, ROOT)
import hex_path_planning as hp  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
DX, DY = 15.0, 17.0
FENCE_1 = (np.array([0, 5, 8, 10, 8, 5, 0, -5, -8, -10, -8, -5, 0]) + DX,
           np.array([15, 10, 5, 0, -5, -10, -15, -10, -5, 0, 5, 10, 15]) + DY)
FENCE_2 = (np.array([20, 25, 28, 30, 28, 25, 20, 15, 12, 10, 12, 15, 20]) + DX,
           np.array([35, 30, 25, 20, 15, 10, 5, 10, 15, 20, 25, 30, 35]) + DY)
CIRCLES = [((3 + DX, 9.5 + DY), 5.0), ((-6.5 + DX, -2.5 + DY), 5.0)]   # test_12's no-go zones


def field():
    hp.field_size = 60
    img, valid, _ = hp.make_reference_field()
    mask, *_ = hp.segment_field(img, valid)
    n = mask.shape[0]
    yy, xx = np.mgrid[0:n, 0:n]
    fx_, fy_ = xx / hp.pixels_per_unit, hp.field_size - yy / hp.pixels_per_unit
    for (cx, cy), r in CIRCLES:
        mask |= (fx_ - cx) ** 2 + (fy_ - cy) ** 2 <= r ** 2
    return mask, img


def count(mask, fence, sx, sy, rot):
    g = hp.build_waypoint_graph(mask, fence[0], fence[1], sx, sy, rot)
    return len(hp.largest_component(g["adj"])), g


def candidates():
    out = []
    for rot in np.linspace(0, 60, 10, endpoint=False):
        for u in np.arange(6) / 6:
            for v in np.arange(6) / 6:
                out.append((*hp.lattice_shift(float(u), float(v), float(rot)), float(rot)))
    return out


def combined_tour(parts):
    """One closed tour over both fences. parts: list of (graph, comp)."""
    xs, ys, offsets, adj = [], [], [], []
    for g, comp in parts:
        index = {c: k for k, c in enumerate(comp)}
        off = len(xs)
        offsets.append(off)
        for c in comp:
            xs.append(g["x"][c])
            ys.append(g["y"][c])
            adj.append({index[d] + off: w for d, w in g["adj"][c].items() if d in index})
    x, y = np.array(xs), np.array(ys)
    nodes = list(range(len(x)))
    dist, _ = hp.all_pairs_shortest(adj, nodes)
    straight = np.hypot(x[:, None] - x[None, :], y[:, None] - y[None, :])
    dist[np.isinf(dist)] = straight[np.isinf(dist)]           # between the fences: straight flight
    start = int(np.argmin(y))
    order = hp.improve_tour(hp.solve_tsp_nearest_neighbor(dist, start), dist)
    return {"hexagons": len(x), "length": float(hp.calculate_total_distance(order, dist)),
            "lower_bound": float(len(x) * np.sqrt(3) * hp.radius), "order": order,
            "x": x.tolist(), "y": y.tolist()}


def run():
    t0 = time.perf_counter()
    mask, img = field()
    cands = candidates()
    scores = []
    for sx, sy, rot in cands:
        n1, _ = count(mask, FENCE_1, sx, sy, rot)
        n2, _ = count(mask, FENCE_2, sx, sy, rot)
        scores.append((n1, n2, sx, sy, rot))
    shared = max(scores, key=lambda s: s[0] + s[1])
    sep1 = max(scores, key=lambda s: s[0])
    sep2 = max(scores, key=lambda s: s[1])

    def graphs(p1, p2):
        _, g1 = count(mask, FENCE_1, *p1)
        _, g2 = count(mask, FENCE_2, *p2)
        return [(g1, hp.largest_component(g1["adj"])), (g2, hp.largest_component(g2["adj"]))]

    shared_parts = graphs(shared[2:], shared[2:])
    sep_parts = graphs(sep1[2:], sep2[2:])
    res = {
        "shared": {"fence_1": shared[0], "fence_2": shared[1], "total": shared[0] + shared[1],
                   "rotation": shared[4], "tour": combined_tour(shared_parts)},
        "separate": {"fence_1": sep1[0], "fence_2": sep2[1], "total": sep1[0] + sep2[1],
                     "rotation_1": sep1[4], "rotation_2": sep2[4], "tour": combined_tour(sep_parts)},
        "placements": len(cands), "seconds": time.perf_counter() - t0,
        "fence_1": [FENCE_1[0].tolist(), FENCE_1[1].tolist()], "fence_2": [FENCE_2[0].tolist(), FENCE_2[1].tolist()],
        "circles": CIRCLES,
    }
    for k in ("shared", "separate"):
        r = res[k]
        print(f"{k:9s}: fence 1 {r['fence_1']} + fence 2 {r['fence_2']} = {r['total']} hexagons, "
              f"one tour over both {r['tour']['length']:.1f} (lower bound {r['tour']['lower_bound']:.1f})")
    with open(os.path.join(HERE, "results.json"), "w") as f:
        json.dump(res, f)
    return res, mask, img, shared_parts, sep_parts


if __name__ == "__main__":
    run()
