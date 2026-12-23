"""
Case 7: plan the coverage path with segmentation uncertainty.

Cases 1-4 turn the segmentation into a hard yes/no mask (a hexagon is no-go when
30% or more of it is no-go). A segmentation heatmap is really a confidence map, so
here each hexagon h gets a probability p_h that it is no-go:

    p_h = mean of the no-go probability over 37 points inside the hexagon

Real field: p = 1 on red, orange and yellow, and the heatmap's own scale from blue (0)
to yellow (1) elsewhere. Test field: the no-go mask blurred over about one hexagon,
which mimics a segmentation that is unsure near the edges of shrubs and buildings.

For a threshold tau, the drone may stop only at hexagons with p_h <= tau. For the
coverage tour through those hexagons (stops and the hexagons it passes over):

    expected no-go entries  E(tau) = sum_{h on route} p_h
    mission risk            R(tau) = 1 - prod_{h on route} (1 - p_h)

The chance-constrained choice is the threshold that covers the most hexagons while
E(tau) <= epsilon. Lowering tau trades coverage for safety; the hard 30% rule is one
point on that curve.

Run from the repository root:  python cases/07_uncertainty/uncertainty.py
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
HEATMAP = os.path.join(ROOT, "cases", "02_real_field", "segmentation_heatmap.jpg")
TAUS = [0.02, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5, 0.7]
EPSILONS = [0.5, 1.0, 2.0]


def load(kind):
    """Returns the hard mask, the no-go probability map, the fence and the placement used in cases 1-2."""
    if kind == "test":
        hp.field_size = 60
        img, valid, (fx, fy) = hp.make_reference_field()
        mask, *_ = hp.segment_field(img, valid)
        k = int(1.5 * hp.radius * hp.pixels_per_unit)
        prob = np.clip(hp.box_blur(mask.astype(float), k), 0, 1)
        prob = np.maximum(prob, mask * 1.0)
        case = "01_test_field"
    else:
        hp.field_size = 80
        no_go, valid = hp.mask_from_heatmap(HEATMAP)
        mask = no_go | ~valid
        fx, fy = hp.fence_from_valid(valid)
        prob = hp.risk_from_heatmap(HEATMAP)
        prob = np.where(mask, 1.0, prob)
        case = "02_real_field"
    with open(os.path.join(ROOT, "cases", case, "results.json")) as f:
        opt = json.load(f)["results"]["placement"]["optimized"]
    return mask, prob, fx, fy, (opt["shift_x"], opt["shift_y"], opt["rotation"])


def cell_probabilities(prob, gx, gy):
    return np.array([hp.cell_nogo_fraction(prob, x, y) for x, y in zip(gx, gy)])


def plan(cx, cy, p, allowed, rot, prob):
    """Coverage tour through the allowed hexagons (largest connected part); route risk from p."""
    idx = np.flatnonzero(allowed)
    x, y = cx[idx], cy[idx]
    step = np.sqrt(3) * hp.radius
    adj = [dict() for _ in idx]
    for a in range(len(idx)):
        d = np.hypot(x - x[a], y - y[a])
        for b in np.flatnonzero((d > 0) & (d < step * 1.01)):
            t = np.linspace(0, 1, 15)
            seg = hp.mask_value(prob, x[a] + (x[b] - x[a]) * t, y[a] + (y[b] - y[a]) * t)
            if seg.max() < 1.0:                       # never cross a certain no-go pixel
                adj[a][int(b)] = float(d[b])
    comp = hp.largest_component(adj)
    nodes = sorted(comp)
    dist, prev = hp.all_pairs_shortest(adj, nodes)
    start = nodes.index(min(nodes, key=lambda k: (y[k], x[k])))
    sub_x, sub_y = x[nodes], y[nodes]
    order = hp.improve_tour(hp.boustrophedon_order(list(range(len(nodes))), sub_x, sub_y, rot, start), dist)
    route = hp.expand_tour(order, nodes, prev)
    ph = p[idx][route]
    return {"hexagons": len(nodes), "length": float(hp.calculate_total_distance(order, dist)),
            "expected_entries": float(ph.sum()), "risk": float(1 - np.prod(1 - ph)),
            "worst_p": float(ph.max()), "route": [int(idx[r]) for r in route]}


def run():
    out = {}
    for label, kind in (("Test field", "test"), ("Real field", "real")):
        t0 = time.perf_counter()
        mask, prob, fx, fy, (sx, sy, rot) = load(kind)
        g = hp.build_waypoint_graph(mask, fx, fy, sx, sy, rot)
        cx, cy = g["all_x"], g["all_y"]
        p = cell_probabilities(prob, cx, cy)
        hard_allowed = ~g["all_nogo"]
        print(f"\n===== {label}: {len(cx)} hexagons in the field =====")
        res = {"hexagons_in_field": int(len(cx)), "thresholds": {}, "p": p.round(4).tolist(),
               "x": cx.tolist(), "y": cy.tolist(), "rotation": rot, "fence": {"x": fx.tolist(), "y": fy.tolist()}}
        hard = plan(cx, cy, p, hard_allowed, rot, prob)
        res["hard_rule"] = hard
        print(f"  hard 30% rule : {hard['hexagons']} hexagons, length {hard['length']:.1f}, "
              f"expected no-go entries {hard['expected_entries']:.2f}, risk {100 * hard['risk']:.1f}%")
        for tau in TAUS:
            r = plan(cx, cy, p, p <= tau, rot, prob)
            res["thresholds"][str(tau)] = r
            print(f"  tau {tau:4.2f}      : {r['hexagons']} hexagons, length {r['length']:.1f}, "
                  f"expected no-go entries {r['expected_entries']:.2f}, risk {100 * r['risk']:.1f}%")
        res["chance_constrained"] = {}
        for eps in EPSILONS:
            ok = [(float(t), r) for t, r in res["thresholds"].items() if r["expected_entries"] <= eps]
            if ok:
                t, r = max(ok, key=lambda tr: (tr[1]["hexagons"], -tr[1]["expected_entries"]))
                res["chance_constrained"][str(eps)] = {"tau": t, "hexagons": r["hexagons"],
                                                       "expected_entries": r["expected_entries"]}
                print(f"  epsilon {eps}: tau {t}, {r['hexagons']} hexagons, E = {r['expected_entries']:.2f}")
        res["seconds"] = time.perf_counter() - t0
        out[label] = res
    with open(os.path.join(HERE, "results.json"), "w") as f:
        json.dump(out, f)
    return out


if __name__ == "__main__":
    run()
