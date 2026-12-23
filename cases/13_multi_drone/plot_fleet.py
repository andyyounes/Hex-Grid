"""Charts and an animation for case 13. Run from the repository root after coordinate.py."""
import glob
import json
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, ROOT)
import hex_path_planning as hp  # noqa: E402
import plot_results as pr  # noqa: E402

COLORS = ["#e63946", "#1d3557", "#2a9d8f", "#f4a261"]
STRAT = {"none": "no coordination", "delays": "departure delays", "layers": "height layers"}
CASES = {"test_field": "01_test_field", "real_field": "02_real_field"}


def field_axes(ax, field):
    d = json.load(open(os.path.join(ROOT, "cases", CASES[field], "results.json")))
    hp.field_size = d["params"]["field_size"]
    pr.BACKGROUND = os.path.join(ROOT, "cases", CASES[field], "results_field.png")
    pr.draw_grid(ax, d["cells"], d["params"]["rotation"], d["fence"])
    return d["params"]["field_size"]


def main():
    res = json.load(open(os.path.join(HERE, "results.json")))
    plans, scale = res["plans"], res["settings"]["scale"]
    fields = ["test_field", "real_field"]

    fig, axes = plt.subplots(1, 4, figsize=(26, 6))
    for col, field in enumerate(fields):
        ax = axes[col]
        ks = [1, 2, 3, 4]
        w = 0.26
        for i, s in enumerate(["none", "delays", "layers"]):
            vals = [next((p["makespan_s"] / 60 for p in plans if p["field"] == field and p["drones"] == k
                          and (p["strategy"] == s or k == 1)), 0) for k in ks]
            ax.bar(np.arange(4) + (i - 1) * w, vals, w, label=STRAT[s], color=["#bbbbbb", "#457b9d", "#2a9d8f"][i])
        ax.set_xticks(range(4), [f"{k} drone{'s' if k > 1 else ''}" for k in ks])
        ax.set_ylabel("time to cover the whole field (min)")
        one = next(p for p in plans if p["field"] == field and p["drones"] == 1)["makespan_s"] / 60
        three = next(p for p in plans if p["field"] == field and p["drones"] == 3 and p["strategy"] == "layers")
        ax.set_title(f"{field.replace('_', ' ').capitalize()}: {one:.0f} min with one drone, "
                     f"{three['makespan_s'] / 60:.0f} min with three")
        ax.legend()
        ax = axes[2 + col]
        for i, s in enumerate(["none", "delays", "layers"]):
            vals = [next((p["conflicts"] for p in plans if p["field"] == field and p["drones"] == k
                          and p["strategy"] == s), 0) for k in [2, 3, 4]]
            ax.bar(np.arange(3) + (i - 1) * w, vals, w, label=STRAT[s], color=["#bbbbbb", "#457b9d", "#2a9d8f"][i])
        ax.set_xticks(range(3), ["2 drones", "3 drones", "4 drones"])
        ax.set_ylabel(f"times two drones came closer than {res['settings']['d_safe']:.0f} m")
        worst = min(p["min_separation_m"] for p in plans if p["field"] == field and p["strategy"] == "none"
                    and p["min_separation_m"] is not None)
        ax.set_title(f"{field.replace('_', ' ').capitalize()}: without coordination drones came {worst:.2f} m apart\n"
                     "both planned strategies keep every pair apart")
        ax.legend()
    fig.tight_layout()
    pr.save_panels(fig, os.path.join(HERE, "fleet.png"),
                   names=["time_test", "time_real", "conflicts_test", "conflicts_real"])
    plt.close(fig)

    # schedule (Gantt) and paths for 3 drones with height layers
    for field in fields:
        p = next(q for q in plans if q["field"] == field and q["drones"] == 3 and q["strategy"] == "layers")
        log_path = os.path.join(HERE, "logs", f"kinematic_{field}_3_layers.json")
        fl = json.load(open(log_path))
        log = np.array(fl["log"])
        fig, axes = plt.subplots(1, 2, figsize=(16, 6.5))
        ax = axes[0]
        for d in range(3):
            z = log[:, 3 + 3 * d]
            flying = z > 0.25
            edges = np.flatnonzero(np.diff(np.r_[0, flying.astype(int), 0]))
            for a, b in zip(edges[::2], edges[1::2]):
                ax.barh(d, (log[b - 1, 0] - log[a, 0]) / 60, left=log[a, 0] / 60, color=COLORS[d], height=0.5)
        ax.set_yticks(range(3), [f"drone {d + 1} ({p['alts'][d]:.1f} m)" for d in range(3)])
        ax.set_xlabel("time (min); gaps are battery swaps on the pad")
        ax.set_title(f"{field.replace('_', ' ').capitalize()}, 3 drones with height layers: done in "
                     f"{fl['time_s'] / 60:.1f} min\nclosest approach {fl['min_separation_m']} m, no safety holds needed")
        ax.invert_yaxis()
        ax = axes[1]
        size = field_axes(ax, field)
        to_u = lambda m: np.asarray(m) / scale + size / 2
        for d in range(3):
            x, y, z = log[:, 1 + 3 * d], log[:, 2 + 3 * d], log[:, 3 + 3 * d]
            m = z > 0.3
            ax.plot(np.where(m, to_u(x), np.nan), np.where(m, to_u(y), np.nan), "-", color=COLORS[d], linewidth=1.3,
                    label=f"drone {d + 1}")
        ax.legend(loc="lower right")
        ax.set_title("Each drone's share of the field")
        fig.tight_layout()
        pr.save_panels(fig, os.path.join(HERE, f"three_drones_{field}.png"), names=["schedule", "paths"])
        plt.close(fig)

    # animation, test field
    fl = json.load(open(os.path.join(HERE, "logs", "kinematic_test_field_3_layers.json")))
    log = np.array(fl["log"])
    fig, ax = plt.subplots(figsize=(5, 5))
    size = field_axes(ax, "test_field")
    to_u = lambda m: np.asarray(m) / scale + size / 2
    trails = [ax.plot([], [], "-", color=COLORS[d], linewidth=1.2)[0] for d in range(3)]
    dots = [ax.plot([], [], "o", color=COLORS[d], markersize=8, markeredgecolor="white")[0] for d in range(3)]
    title = ax.set_title("")
    frames = list(range(0, len(log), max(1, len(log) // 150))) + [len(log) - 1]

    def update(i):
        lo = max(0, i - 150)
        for d in range(3):
            x, y, z = log[lo:i + 1, 1 + 3 * d], log[lo:i + 1, 2 + 3 * d], log[lo:i + 1, 3 + 3 * d]
            trails[d].set_data(np.where(z > 0.3, to_u(x), np.nan), np.where(z > 0.3, to_u(y), np.nan))
            dots[d].set_data([to_u(log[i, 1 + 3 * d])], [to_u(log[i, 2 + 3 * d])])
        title.set_text(f"3 QDrones, height layers: t = {log[i, 0] / 60:.1f} min")
        return trails + dots + [title]

    os.makedirs(os.path.join(HERE, "charts"), exist_ok=True)
    FuncAnimation(fig, update, frames=frames).save(os.path.join(HERE, "charts", "three_drones_test_field.gif"),
                                                   writer=PillowWriter(fps=12), dpi=55)
    plt.close(fig)
    print("charts written")


if __name__ == "__main__":
    main()
