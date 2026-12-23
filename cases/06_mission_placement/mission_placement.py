"""
Case 6: choose the grid by the mission, not by the hexagon count.

Cases 1 and 2 place the grid to fit the most hexagons, then plan the route.
Here the twist and shift are chosen by what the whole mission costs:

    minimise    F(u, v, phi)  (battery flights with a 20% reserve), then E(u, v, phi) (energy)
    subject to  N(u, v, phi) >= N_max - k          (at most k = 3 fewer hexagons than the best count)

where N is the number of free hexagons one path reaches, and F and E come from the
lowest-energy coverage tour (energy = length + 2 x turning in radians) cut into flights
by dynamic programming. Placements are screened by count first (cheap), and the mission is planned
only for up to 40 placements that pass the count constraint.

Run from the repository root:  python cases/06_mission_placement/mission_placement.py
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
BATTERY, RESERVE, BETA = 250.0, 0.2, 2.0
SLACK = 3                     # k: hexagons the mission choice may give up


def load(kind):
    if kind == "test":
        hp.field_size = 60
        img, valid, (fx, fy) = hp.make_reference_field()
        mask, *_ = hp.segment_field(img, valid)
    else:
        hp.field_size = 80
        no_go, valid = hp.mask_from_heatmap(HEATMAP)
        mask = no_go | ~valid
        fx, fy = hp.fence_from_valid(valid)
    return mask, fx, fy


def mission(mask, fx, fy, sx, sy, rot):
    """Plans the mission for one placement and returns its cost."""
    g = hp.build_waypoint_graph(mask, fx, fy, sx, sy, rot)
    x, y, adj = g["x"], g["y"], g["adj"]
    n = len(x)
    nodes = list(range(n))
    dist, _ = hp.all_pairs_shortest(adj, nodes)
    fly = np.isinf(dist)
    dist[fly] = np.hypot(x[:, None] - x[None, :], y[:, None] - y[None, :])[fly]
    base = int(np.argmin(dist.max(axis=1)))
    comp = hp.largest_component(adj)
    start = min(comp, key=lambda k: (y[k], x[k]))          # same start rule as cases 1-4
    nn_full = hp.improve_tour(hp.solve_tsp_nearest_neighbor(dist, start), dist)
    bou = hp.boustrophedon_order(nodes, x, y, rot, start)
    bou_opt = hp.improve_tour(bou, dist)
    tours = [hp.energy_two_opt(o, dist, x, y, BETA) for o in (nn_full, bou_opt, bou)]
    tour = min(tours, key=lambda o: hp.tour_energy(o, dist, x, y, BETA)[0])
    energy, _ = hp.tour_energy(tour, dist, x, y, BETA)
    flights = hp.energy_battery_split(tour, dist, x, y, base, BETA, BATTERY, RESERVE)
    cov, border = hp.area_coverage(g, mask, fx, fy, comp)
    return {"shift_x": float(sx), "shift_y": float(sy), "rotation": float(rot),
            "hexagons": len(comp), "free": n, "flights": len(flights),
            "flight_energy": float(sum(f["energy"] for f in flights)),
            "tour_energy": float(energy), "tour_length": float(hp.calculate_total_distance(tour, dist)),
            "area_coverage": float(cov), "border_coverage": float(border)}


def run():
    out = {}
    for label, kind, case in (("Test field", "test", "01_test_field"), ("Real field", "real", "02_real_field")):
        t0 = time.perf_counter()
        mask, fx, fy = load(kind)
        with open(os.path.join(ROOT, "cases", case, "results.json")) as f:
            opt = json.load(f)["results"]["placement"]["optimized"]
        count_choice = mission(mask, fx, fy, opt["shift_x"], opt["shift_y"], opt["rotation"])

        # screen by count only (cheap): the placement-search grid, random placements,
        # and small moves around the most-hexagons placement
        rng = np.random.default_rng(3)
        cands = []
        for rot in np.linspace(0, 60, 10, endpoint=False):
            for u in np.arange(5) / 5:
                for v in np.arange(5) / 5:
                    cands.append((*hp.lattice_shift(float(u), float(v), float(rot)), float(rot)))
        for _ in range(300):
            rot = float(rng.random() * 60)
            cands.append((*hp.lattice_shift(float(rng.random()), float(rng.random()), rot), rot))
        for _ in range(150):
            rot = float((opt["rotation"] + rng.normal(0, 2.0)) % 60)
            cands.append((opt["shift_x"] + rng.normal(0, 0.4), opt["shift_y"] + rng.normal(0, 0.4), rot))
        screened = []
        for sx, sy, rot in cands:
            g = hp.build_waypoint_graph(mask, fx, fy, sx, sy, rot)
            screened.append((len(hp.largest_component(g["adj"])), sx, sy, rot))
        n_max = max(count_choice["hexagons"], max(s[0] for s in screened))
        passing = sorted((s for s in screened if s[0] >= n_max - SLACK), key=lambda s: -s[0])[:40]
        print(f"\n===== {label} =====\n  {len(screened)} placements screened, {len(passing)} within {SLACK} "
              f"hexagons of the best count ({n_max})")
        planned = [mission(mask, fx, fy, sx, sy, rot) for _, sx, sy, rot in passing]
        planned.append(count_choice)
        best = min(planned, key=lambda m: (m["flights"], m["flight_energy"]))
        out[label] = {"count_choice": count_choice, "mission_choice": best, "n_max": n_max, "slack": SLACK,
                      "screened": len(screened), "planned": planned, "seconds": time.perf_counter() - t0}
        for name, m in (("Most hexagons (cases 1-2)", count_choice), ("Chosen by the mission", best)):
            print(f"  {name:27s} twist {m['rotation']:5.1f}  hexagons {m['hexagons']}  flights {m['flights']}  "
                  f"flight energy {m['flight_energy']:.0f}  tour energy {m['tour_energy']:.0f}  "
                  f"area {100 * m['area_coverage']:.1f}%  border {100 * m['border_coverage']:.1f}%")
        print(f"  ({time.perf_counter() - t0:.0f} s)")
    with open(os.path.join(HERE, "results.json"), "w") as f:
        json.dump(out, f, indent=1)
    return out


if __name__ == "__main__":
    run()
