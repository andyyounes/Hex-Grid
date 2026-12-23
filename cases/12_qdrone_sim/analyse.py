"""
Fits the simulated flight times to the energy model of case 4, and draws the flights.

For every flight: L = planned route length (m), Theta = total turning (rad), S = hexagons it
stops at. A least-squares fit of the measured flight time

    T = a * L + b * Theta + c * S + d

gives the time one radian of turning costs (b) next to the time one metre costs (a), so the
turn cost in distance units is beta_sim = (b / a) / scale field units per radian, which can be
compared with the beta = 2 assumed in case 4.

Run from the repository root after qdrone_missions.py:
  python cases/12_qdrone_sim/analyse.py [--backend kinematic|qlabs]
"""
import argparse
import glob
import json
import math
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)
import plot_results as pr  # noqa: E402


def features(points):
    L = sum(math.dist(a[:2], b[:2]) for a, b in zip(points, points[1:]))
    theta = 0.0
    for k in range(1, len(points) - 1):
        a, b, c = points[k - 1], points[k], points[k + 1]
        u, w = (b[0] - a[0], b[1] - a[1]), (c[0] - b[0], c[1] - b[1])
        nu, nw = math.hypot(*u), math.hypot(*w)
        if nu > 1e-9 and nw > 1e-9:
            theta += math.acos(max(-1.0, min(1.0, (u[0] * w[0] + u[1] * w[1]) / (nu * nw))))
    stops = sum(1 for p in points if p[2])
    return L, theta, stops


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", choices=["kinematic", "qlabs"], default="kinematic")
    a = ap.parse_args()
    summary = json.load(open(os.path.join(HERE, "logs", f"summary_{a.backend}.json")))
    scale, hover = summary["settings"]["scale"], summary["settings"]["hover"]
    rows = []
    for field in summary["fields"]:
        for path in sorted(glob.glob(os.path.join(HERE, "logs", f"{a.backend}_{field}", "flight_*.json"))):
            r = json.load(open(path))
            L, th, S = features(r["points"])
            rows.append({"field": field, "flight": os.path.basename(path)[7:9], "L": L, "theta": th, "S": S,
                         "T": r["time_s"], "T_moving": r["time_s"] - S * hover, "completed": r["completed"]})
    X = np.array([[r["L"], r["theta"], r["S"], 1.0] for r in rows])
    T = np.array([r["T"] for r in rows])
    coef, *_ = np.linalg.lstsq(X, T, rcond=None)
    pred = X @ coef
    r2 = 1 - ((T - pred) ** 2).sum() / ((T - T.mean()) ** 2).sum()
    a_m, b_rad, c_stop, d0 = coef
    beta_sim = (b_rad / a_m) / scale
    result = {"backend": a.backend, "flights": len(rows), "coef": {"per_metre_s": a_m, "per_radian_s": b_rad,
              "per_stop_s": c_stop, "constant_s": d0}, "r2": r2, "beta_sim_field_units_per_rad": beta_sim,
              "beta_assumed": 2.0, "scale_m_per_unit": scale, "rows": rows}
    with open(os.path.join(HERE, f"analysis_{a.backend}.json"), "w") as f:
        json.dump(result, f, indent=1)
    print(f"{len(rows)} flights, R^2 = {r2:.3f}")
    print(f"time per metre {a_m:.2f} s, per radian of turning {b_rad:.2f} s, per stop {c_stop:.2f} s, constant {d0:.1f} s")
    print(f"turn cost from the simulation: {beta_sim:.2f} field units per radian (case 4 assumed 2.0)")

    # charts: measured vs predicted time, and one flight's trajectory over the field
    fig, axes = plt.subplots(1, 2, figsize=(15, 6.5))
    ax = axes[0]
    for field, col in (("test_field", "#2a9d8f"), ("real_field", "#e63946")):
        idx = [i for i, r in enumerate(rows) if r["field"] == field]
        ax.scatter(pred[idx], T[idx], color=col, label=field.replace("_", " "), s=40)
    lo, hi = T.min() * 0.95, T.max() * 1.05
    ax.plot([lo, hi], [lo, hi], "--", color="#999")
    ax.set_xlabel("predicted time from length, turning and stops (s)")
    ax.set_ylabel("simulated flight time (s)")
    ax.set_title(f"{a.backend.capitalize()} QDrone flights: time model fits with R² = {r2:.2f}\n"
                 f"one radian of turning costs {b_rad:.2f} s, like {beta_sim:.1f} field units of flight")
    ax.legend()

    ax = axes[1]
    d = json.load(open(os.path.join(ROOT, "cases", "01_test_field", "results.json")))
    size = d["params"]["field_size"]
    pr.BACKGROUND = os.path.join(ROOT, "cases", "01_test_field", "results_field.png")
    pr.draw_grid(ax, d["cells"], d["params"]["rotation"], d["fence"])
    fl = json.load(open(os.path.join(HERE, "logs", f"{a.backend}_test_field", "flight_01.json")))
    log = np.array(fl["log"])
    to_u = lambda m: m / scale + size / 2
    ax.plot(to_u(log[:, 1]), to_u(log[:, 2]), "-", color="#7b2cbf", linewidth=1.8, label="flown")
    pts = np.array([p[:2] for p in fl["points"]])
    ax.plot(to_u(pts[:, 0]), to_u(pts[:, 1]), "o", color="#1d3557", markersize=3, label="planned stops")
    ax.legend(loc="lower right")
    ax.set_title(f"Test field, flight 1: {fl['stops']} stops, {fl['time_s']:.0f} s, {fl['flown_m']:.1f} m flown")
    fig.tight_layout()
    pr.save_panels(fig, os.path.join(HERE, f"{a.backend}_flights.png"), names=["time_model", "test_flight_1"])
    plt.close(fig)

    # animation of test field flight 1, seen from above
    fig, ax = plt.subplots(figsize=(5, 5))
    pr.draw_grid(ax, d["cells"], d["params"]["rotation"], d["fence"])
    trail, = ax.plot([], [], "-", color="#7b2cbf", linewidth=1.8)
    dot, = ax.plot([], [], "o", color="#e63946", markersize=9)
    title = ax.set_title("")
    step = max(1, len(log) // 90)
    frames = list(range(0, len(log), step)) + [len(log) - 1]

    def update(i):
        trail.set_data(to_u(log[:i + 1, 1]), to_u(log[:i + 1, 2]))
        dot.set_data([to_u(log[i, 1])], [to_u(log[i, 2])])
        title.set_text(f"QDrone 2 flight 1 ({a.backend}): t = {log[i, 0]:.0f} s, altitude {log[i, 3]:.1f} m")
        return trail, dot, title

    anim = FuncAnimation(fig, update, frames=frames, blit=False)
    os.makedirs(os.path.join(HERE, "charts"), exist_ok=True)
    anim.save(os.path.join(HERE, "charts", f"{a.backend}_test_flight_1.gif"), writer=PillowWriter(fps=12), dpi=55)
    plt.close(fig)
    print("charts written")


if __name__ == "__main__":
    main()
