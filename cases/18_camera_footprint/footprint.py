"""
Case 18: hexagon size from the camera footprint.

So far the hexagon radius was fixed (0.5 m in the QLabs scene). But the hexagon is there for the photo: each
photo should cover its whole hexagon, and the camera's footprint on the ground grows with the flying height.
So the height decides the largest hexagon one photo still covers, and the hexagon size decides how many photo
stops, flights and minutes a field takes.

Footprint of a downward camera with horizontal and vertical fields of view FOV_h, FOV_v at height h:

    W = 2 h tan(FOV_h / 2),   H = 2 h tan(FOV_v / 2)

A hexagon of circumradius r, flat side down, is 2r wide and sqrt(3) r tall. It fits in the photo, with a margin
m for the drone's drift while it hovers, when

    r <= (1 - m) * min(W / 2, H / sqrt(3))

and the photo's ground resolution is W / pixels across.

For each height this script takes the largest hexagon that fits, plans the field with it (case 14's planner on
case 14's overview photo) and reports hexagons, flights, energy, an estimate of the flying time and the
centimetres per pixel.

Run from the repository root:
  python cases/18_camera_footprint/footprint.py
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
for sub in ("", "cases/12_qdrone_sim", "cases/14_onsite_planning"):
    sys.path.insert(0, os.path.join(ROOT, sub))
import hex_path_planning as hp  # noqa: E402
import plan_onsite as po  # noqa: E402
import field_scene as fs  # noqa: E402

FOV_H = math.radians(70.0)     # QDrone 2 downward camera, as assumed in case 14 (35 deg either side)
PIXELS = (640, 480)            # the photo size case 12 asks the downward camera for
FOV_V = 2 * math.atan(math.tan(FOV_H / 2) * PIXELS[1] / PIXELS[0])


def footprint(h):
    return 2 * h * math.tan(FOV_H / 2), 2 * h * math.tan(FOV_V / 2)


def hex_radius_for(h, margin=0.15):
    W, H = footprint(h)
    return (1 - margin) * min(W / 2, H / math.sqrt(3))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--field", choices=["test_field", "real_field", "both"], default="both")
    ap.add_argument("--heights", type=float, nargs="*", default=[0.75, 1.0, 1.5, 2.0, 2.5, 3.0])
    ap.add_argument("--margin", type=float, default=0.15, help="share of the hexagon kept free for drift")
    ap.add_argument("--scale", type=float, default=0.25)
    ap.add_argument("--budget", type=int, default=120)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--hover", type=float, default=1.0)
    a = ap.parse_args()
    fields = ["test_field", "real_field"] if a.field == "both" else [a.field]
    rows = []
    r0 = hp.radius
    for field in fields:
        img = po.render_overview(field, a.scale)
        calib = fs.calibration_points(field, a.scale)
        for h in a.heights:
            r_m = hex_radius_for(h, a.margin)
            hp.radius = r_m / a.scale                      # the planner works in field units
            inp = po.build_planner_inputs(img, calib, a.scale)
            t0 = time.perf_counter()
            try:
                p = po.plan(inp["mask"], inp["plan_fence_x"], inp["plan_fence_y"], a.budget, 250.0)
            except Exception as e:                         # too few hexagons to plan with
                print(f"{field} {h} m: {e}")
                continue
            W, H = footprint(h)
            n = p["count"]
            L_m = p["tour_length"] * a.scale
            fly_min = (L_m / a.speed + n * (a.hover + 1.0) + len(p["flights"]) * 2 * h / 0.5) / 60
            row = {"field": field, "height_m": h, "hex_radius_m": round(r_m, 3), "footprint_m": [round(W, 2), round(H, 2)],
                   "cm_per_pixel": round(100 * W / PIXELS[0], 2), "hexagons": n, "flights": len(p["flights"]),
                   "tour_m": round(L_m, 1), "energy": round(sum(f["energy"] for f in p["flights"]), 1),
                   "flying_min_one_drone": round(fly_min, 1), "planning_s": round(time.perf_counter() - t0, 1)}
            rows.append(row)
            print(f"{field} {h:4.2f} m: hexagon {r_m:.2f} m, {n} hexagons, {len(p['flights'])} flights, "
                  f"{fly_min:.1f} min for one drone, {row['cm_per_pixel']} cm per pixel")
    hp.radius = r0
    with open(os.path.join(HERE, "results.json"), "w") as f:
        json.dump({"fov_h_deg": math.degrees(FOV_H), "fov_v_deg": round(math.degrees(FOV_V), 1),
                   "pixels": PIXELS, "margin": a.margin, "rows": rows}, f, indent=1)
    draw(rows)


def draw(rows):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out = os.path.join(HERE, "charts")
    os.makedirs(out, exist_ok=True)
    for key, label, name in (("hexagons", "photo stops (hexagons)", "1_hexagons"),
                             ("flying_min_one_drone", "flying time, one drone (min)", "2_time"),
                             ("flights", "battery flights", "3_flights")):
        fig, ax1 = plt.subplots(figsize=(6.4, 3.8))
        for field, col in (("test_field", "#2ba39a"), ("real_field", "#2f3f6b")):
            rr = [r for r in rows if r["field"] == field]
            if rr:
                ax1.plot([r["height_m"] for r in rr], [r[key] for r in rr], "o-", color=col,
                         label=field.replace("_", " "))
        ax1.set_xlabel("flying height (m)")
        ax1.set_ylabel(label)
        ax2 = ax1.twiny()
        hs = sorted({r["height_m"] for r in rows})
        ax2.set_xlim(ax1.get_xlim())
        ax2.set_xticks(hs)
        ax2.set_xticklabels([f"{hex_radius_for(h):.2f}" for h in hs], fontsize=7)
        ax2.set_xlabel("largest hexagon a photo covers (radius, m)", fontsize=8)
        ax1.legend(fontsize=8)
        ax1.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(out, f"footprint_{name}.png"), dpi=130)
        plt.close(fig)


if __name__ == "__main__":
    main()
