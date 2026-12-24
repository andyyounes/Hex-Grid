"""
Case 8: a point that walks around the border.

From my mentor's notes: "Have a point that walks around the border, change your angles."
Instead of searching random shifts, a hexagon centre is pinned to a point p on the fence,
moved inward by a margin delta, and the grid is twisted around it:

    for every point p_k along the fence (one step every r of perimeter),
    for every margin delta in {r/2, sqrt(3) r / 2},
    for every twist phi in [0, 60) degrees (steps of 4 degrees):
        place the grid so one hexagon centre sits at p_k + delta * n_k   (n_k = inward normal)
        score = hexagons in one path, then border-strip coverage

This puts hexagons right against the fence where coverage is usually lost, and compares
the result with the grid search, Monte Carlo and GA used in cases 1-2.

Run from the repository root:  python cases/08_border_walk/border_walk.py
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


def load(kind):
    if kind == "test":
        hp.field_size = 60
        img, valid, (fx, fy) = hp.make_reference_field()
        mask, *_ = hp.segment_field(img, valid)
        case = "01_test_field"
    else:
        hp.field_size = 80
        no_go, valid = hp.mask_from_heatmap(HEATMAP)
        mask = no_go | ~valid
        fx, fy = hp.fence_from_valid(valid)
        case = "02_real_field"
    with open(os.path.join(ROOT, "cases", case, "results.json")) as f:
        placement = json.load(f)["results"]["placement"]
    return mask, np.asarray(fx, float), np.asarray(fy, float), placement


def walk_points(fx, fy, step):
    """Points every `step` along the closed fence, with inward unit normals."""
    px, py = list(fx), list(fy)
    if (px[0], py[0]) != (px[-1], py[-1]):
        px.append(px[0])
        py.append(py[0])
    area = 0.5 * sum(px[i] * py[i + 1] - px[i + 1] * py[i] for i in range(len(px) - 1))
    sign = 1.0 if area > 0 else -1.0                       # counter-clockwise: inward is to the left
    pts = []
    for i in range(len(px) - 1):
        ax, ay, bx, by = px[i], py[i], px[i + 1], py[i + 1]
        seg = np.hypot(bx - ax, by - ay)
        if seg < 1e-9:
            continue
        nx_, ny_ = sign * -(by - ay) / seg, sign * (bx - ax) / seg
        for t in np.arange(0, seg, step):
            pts.append((ax + (bx - ax) * t / seg, ay + (by - ay) * t / seg, nx_, ny_))
    return pts


def run():
    out = {}
    for label, kind in (("Test field", "test"), ("Real field", "real")):
        t0 = time.perf_counter()
        mask, fx, fy, placement = load(kind)
        r = hp.radius
        pts = walk_points(fx, fy, r)
        twists = np.arange(0, 60, 4.0)
        margins = (r / 2, np.sqrt(3) * r / 2)
        best, history, evals = None, [], 0
        scored = []
        for (x0, y0, nx_, ny_) in pts:
            for delta in margins:
                ax, ay = x0 + delta * nx_, y0 + delta * ny_
                for phi in twists:
                    sx, sy = ax - hp.field_size / 2, ay - hp.field_size / 2
                    g = hp.build_waypoint_graph(mask, fx, fy, sx, sy, float(phi))
                    count = len(hp.largest_component(g["adj"]))
                    evals += 1
                    scored.append((count, sx, sy, float(phi)))
                    if best is None or count > best[0]:
                        best = (count, sx, sy, float(phi))
                    history.append(best[0])
        # finalists: every placement with the best count, ranked by border-strip coverage (top 25 checked)
        top = sorted([s for s in scored if s[0] == best[0]], key=lambda s: s[3])[:25]
        finals = []
        for count, sx, sy, phi in top:
            g = hp.build_waypoint_graph(mask, fx, fy, sx, sy, phi)
            comp = hp.largest_component(g["adj"])
            cov, border = hp.area_coverage(g, mask, fx, fy, comp)
            finals.append({"hexagons": count, "shift_x": sx, "shift_y": sy, "rotation": phi,
                           "area_coverage": float(cov), "border_coverage": float(border)})
        chosen = max(finals, key=lambda f: (f["border_coverage"], f["area_coverage"]))
        opt = placement["optimized"]
        searches = {k: v["best_count"] for k, v in placement["searches"].items()}
        out[label] = {"border_walk": chosen, "evaluations": evals, "walk_points": len(pts),
                      "found_at": int(np.argmax(np.array(history) >= best[0])) + 1,
                      "cases_1_2": {"hexagons": opt["hexagons_in_one_path"], "area_coverage": opt["area_coverage"],
                                    "border_coverage": opt["border_coverage"], "rotation": opt["rotation"]},
                      "search_best_counts": searches, "seconds": time.perf_counter() - t0}
        print(f"\n===== {label} =====")
        print(f"  {len(pts)} points along the fence, {evals} placements, best found after {out[label]['found_at']}")
        print(f"  border walk   : {chosen['hexagons']} hexagons, area {100 * chosen['area_coverage']:.1f}%, "
              f"border strip {100 * chosen['border_coverage']:.1f}%, twist {chosen['rotation']:.0f}")
        print(f"  cases 1-2 pick: {opt['hexagons_in_one_path']} hexagons, area {100 * opt['area_coverage']:.1f}%, "
              f"border strip {100 * opt['border_coverage']:.1f}%  (searches: {searches})")
    with open(os.path.join(HERE, "results.json"), "w") as f:
        json.dump(out, f, indent=1)
    return out


def run_all():
    """Border-strip coverage scored for every placement of the border walk, not only the finalists: the full
    trade-off between hexagons in one path and border coverage (the Pareto front)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    res = {}
    for label, kind in (("Test field", "test"), ("Real field", "real")):
        t0 = time.perf_counter()
        mask, fx, fy, placement = load(kind)
        r = hp.radius
        rows = []
        for (x0, y0, nx_, ny_) in walk_points(fx, fy, r):
            for delta in (r / 2, np.sqrt(3) * r / 2):
                ax, ay = x0 + delta * nx_, y0 + delta * ny_
                for phi in np.arange(0, 60, 4.0):
                    sx, sy = ax - hp.field_size / 2, ay - hp.field_size / 2
                    g = hp.build_waypoint_graph(mask, fx, fy, sx, sy, float(phi))
                    comp = hp.largest_component(g["adj"])
                    cov, border = hp.area_coverage(g, mask, fx, fy, comp)
                    rows.append((len(comp), float(cov), float(border), sx, sy, float(phi)))
        A = np.array(rows)
        best_n = A[:, 0].max()
        old = max((x for x in rows if x[0] == best_n), key=lambda x: x[2])       # most hexagons, then border
        top_border = max(rows, key=lambda x: (x[2], x[0]))                        # most border, then hexagons
        # Pareto front: no other placement has both more hexagons and more border coverage
        order = sorted(rows, key=lambda x: (-x[0], -x[2]))
        front, best_b = [], -1.0
        for x in order:
            if x[2] > best_b + 1e-9:
                front.append(x)
                best_b = x[2]
        # a balanced pick: at most 1% fewer hexagons than the best, then the most border
        bal = max((x for x in rows if x[0] >= 0.99 * best_n), key=lambda x: (x[2], x[0]))
        opt = placement["optimized"]
        key = lambda x: {"hexagons": int(x[0]), "area_coverage": round(x[1], 4), "border_coverage": round(x[2], 4),
                         "rotation": x[5]}
        res[label] = {"placements": len(rows), "most_hexagons": key(old), "most_border": key(top_border),
                      "within_1pct_most_border": key(bal), "pareto_front": [key(x) for x in front],
                      "cases_1_2": {"hexagons": opt["hexagons_in_one_path"], "border_coverage": opt["border_coverage"]},
                      "seconds": round(time.perf_counter() - t0, 1)}
        print(f"{label}: {len(rows)} placements scored in {res[label]['seconds']} s; most hexagons {key(old)}; "
              f"most border {key(top_border)}; within 1% {key(bal)}; front of {len(front)}")
        fig, ax = plt.subplots(figsize=(6.4, 4.2))
        ax.scatter(A[:, 0], 100 * A[:, 2], s=4, color="#bbbbbb", label="every placement of the border walk")
        F = np.array(front)
        ax.plot(F[:, 0], 100 * F[:, 2], "o-", color="#2ba39a", ms=4, label="best trade-offs (Pareto front)")
        ax.plot(opt["hexagons_in_one_path"], 100 * opt["border_coverage"], "*", color="#e0464e", ms=12,
                label="cases 1-2 pick")
        ax.plot(bal[0], 100 * bal[2], "D", color="#2f3f6b", ms=7, label="within 1% of the most hexagons")
        ax.set_xlabel("hexagons in one path")
        ax.set_ylabel("border strip covered (%)")
        ax.set_xlim(0.9 * best_n, best_n + 3)
        ax.set_title(f"{label}: hexagons against border coverage", fontsize=10)
        ax.legend(fontsize=7, loc="lower left")
        ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(HERE, "charts", f"{kind}_field_border_walk_3_pareto.png"), dpi=130)
        plt.close(fig)
    with open(os.path.join(HERE, "results_all_placements.json"), "w") as f:
        json.dump(res, f, indent=1)
    return res


if __name__ == "__main__":
    if "--all" in sys.argv:
        run_all()
    else:
        run()
