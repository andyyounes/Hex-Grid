"""
Matplotlib charts for deciding which algorithm works best.

  python plot_results.py            -> routes.png and comparison.png
  python plot_results.py --show     -> also opens the windows

Reads results.json (made by hex_path_planning.py); runs it first if it is missing.
"""

import argparse
import json
import os

import matplotlib

if "--show" not in os.sys.argv:
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

import hex_path_planning as hp

COLORS = {
    "Dijkstra": "#e63946", "A*": "#1d3557", "D* Lite": "#f4a261", "BFS": "#2a9d8f",
    "Greedy best-first": "#9b5de5", "tour": "#7b2cbf",
}
FLIGHT_COLORS = ["#e63946", "#2a9d8f", "#1d3557", "#f4a261", "#9b5de5", "#555555"]


def draw_grid(ax, cells, rotation, fence):
    for x, y, nogo in zip(cells["x"], cells["y"], cells["nogo"]):
        vx, vy = hp.hexagon_vertices(x, y, 0.98, rotation)
        ax.add_patch(Polygon(list(zip(vx, vy)), closed=True, facecolor="#8a8a8a" if nogo else "white",
                             edgecolor="#c8c8c8", linewidth=0.6))
    ax.plot(list(fence["x"]) + [fence["x"][0]], list(fence["y"]) + [fence["y"][0]], "k-", linewidth=1.5)
    ax.set_aspect("equal")
    ax.set_xlim(0, hp.field_size)
    ax.set_ylim(0, hp.field_size)
    ax.set_xticks([])
    ax.set_yticks([])


def draw_path(ax, nodes, path, color, width=2, **kw):
    ax.plot([nodes["x"][n] for n in path], [nodes["y"][n] for n in path], "-", color=color,
            linewidth=width, solid_capstyle="round", **kw)


def plot_routes(data, path="routes.png"):
    r = data["results"]
    pl, p2p, rep, cov = r["placement"], r["point_to_point"], r["replanning"], r["coverage"]
    base, nodes, cells, fence = data["baseline"], data["nodes"], data["cells"], data["fence"]
    rot = data["params"]["rotation"]
    start, goal = r["field"]["start"], r["field"]["goal"]

    fig, axes = plt.subplots(2, 3, figsize=(18, 12))

    # 1. before
    ax = axes[0, 0]
    draw_grid(ax, base["cells"], 0.0, fence)
    order = base["old_order"]
    for (p, q), crosses in zip(zip(order, order[1:] + order[:1]), base["old_crossing"]):
        draw_path(ax, base["nodes"], [p, q], "#e63946" if crosses else "#555555", 2.5 if crosses else 1.2)
    b = pl["baseline"]
    ax.set_title(f"1. Before: original grid, straight-line nearest neighbour\n"
                 f"{b['hexagons_in_one_path']} hexagons, tour {b['old_method_length']:.0f}, "
                 f"{b['old_method_legs_crossing_no_go']} legs (red) over no-go zones")

    # 2. after
    ax = axes[0, 1]
    draw_grid(ax, cells, rot, fence)
    best = cov["best"]
    draw_path(ax, nodes, best["route"], COLORS["tour"], 2)
    ax.plot(nodes["x"], nodes["y"], "k.", markersize=3)
    ax.plot(nodes["x"][start], nodes["y"][start], "o", color="#00aa00", markersize=9)
    o = pl["optimized"]
    ax.set_title(f"2. After: optimized grid (twist +{o['rotation']:.1f} deg), one path"
                 + (f", {cov['overflights_in_best_tour']} forced fly-overs" if cov.get("overflights_in_best_tour") else "")
                 + "\n"
                 f"{cov['waypoints']} hexagons, tour {best['length']:.1f} "
                 f"(lower bound {cov['lower_bound']:.1f}), {best['revisits']} repeats")

    # 3. start to goal
    ax = axes[0, 2]
    draw_grid(ax, cells, rot, fence)
    widths = {"Dijkstra": 9, "BFS": 6.5, "A*": 4.5, "D* Lite": 2, "Greedy best-first": 2.5}
    for name in ("Dijkstra", "BFS", "A*", "D* Lite", "Greedy best-first"):
        m = p2p[name]
        draw_path(ax, nodes, m["path"], COLORS[name], widths[name],
                  label=f"{name}: {m['length']:.1f}, {m['expanded']} opened")
    ax.plot(nodes["x"][start], nodes["y"][start], "o", color="#00aa00", markersize=9)
    ax.plot(nodes["x"][goal], nodes["y"][goal], "ko", markersize=9)
    ax.legend(loc="lower right", fontsize=8)
    ax.set_title("3. Start to goal, going around no-go zones")

    # 4. replanning
    ax = axes[1, 0]
    draw_grid(ax, cells, rot, fence)
    for n in rep["blocked"]:
        vx, vy = hp.hexagon_vertices(nodes["x"][n], nodes["y"][n], 0.98, rot)
        ax.add_patch(Polygon(list(zip(vx, vy)), closed=True, facecolor="#222222"))
    draw_path(ax, nodes, p2p["D* Lite"]["path"], "#bbbbbb", 2.5, label="old plan")
    draw_path(ax, nodes, rep["driven"], "#00aa00", 5, label="flown so far")
    m = rep["D* Lite (repair)"]
    draw_path(ax, nodes, m["path"], COLORS["D* Lite"], 4, label=f"D* Lite repair: {m['length']:.1f}")
    ax.plot(nodes["x"][goal], nodes["y"][goal], "ko", markersize=9)
    ax.legend(loc="lower right", fontsize=8)
    ax.set_title(f"4. New no-go zone (black) found mid-flight\nD* Lite opened {m['expanded']} hexagons, "
                 f"A* from scratch {rep['A* (from scratch)']['expanded']}")

    # 5. battery
    ax = axes[1, 1]
    draw_grid(ax, cells, rot, fence)
    for k, fl in enumerate(cov["Battery subzones (go around no-go)"]):
        col = FLIGHT_COLORS[k % len(FLIGHT_COLORS)]
        draw_path(ax, nodes, fl["route"], col, 2, label=f"flight {k + 1}: {fl['waypoints']} hexagons, {fl['length']:.0f}")
        ax.plot([nodes["x"][n] for n in fl["stops"]], [nodes["y"][n] for n in fl["stops"]], ".", color=col)
    ax.plot(nodes["x"][cov["base"]], nodes["y"][cov["base"]], "k*", markersize=16, label="base")
    ax.legend(loc="lower right", fontsize=8)
    ax.set_title(f"5. Battery subzones: {cov['battery_limit']:.0f} per charge")

    # 6. fly over
    ax = axes[1, 2]
    draw_grid(ax, cells, rot, fence)
    fo = cov["Fly over no-go (best)"]
    draw_path(ax, nodes, fo["stops"] + fo["stops"][:1], "#555555", 1.5)
    ax.plot(nodes["x"], nodes["y"], "k.", markersize=3)
    ax.set_title(f"6. Drone allowed to fly over no-go zones\ntour {fo['length']:.1f} "
                 f"vs {best['length']:.1f} going around")

    fig.tight_layout()
    fig.savefig(path, dpi=110)
    return fig


def plot_comparison(data, path="comparison.png"):
    r = data["results"]
    p2p, rep, cov, pl = r["point_to_point"], r["replanning"], r["coverage"], r["placement"]
    fig, axes = plt.subplots(2, 3, figsize=(18, 10))

    names = ["Dijkstra", "A*", "D* Lite", "BFS", "Greedy best-first"]
    cols = [COLORS[n] for n in names]

    def bars(ax, labels, values, colors, title, fmt="{:.1f}"):
        b = ax.bar(range(len(labels)), values, color=colors)
        ax.set_xticks(range(len(labels)))
        ax.set_xticklabels(labels, rotation=20, ha="right", fontsize=9)
        ax.set_title(title)
        for rect, v in zip(b, values):
            ax.text(rect.get_x() + rect.get_width() / 2, rect.get_height(), fmt.format(v),
                    ha="center", va="bottom", fontsize=9)

    bars(axes[0, 0], names, [p2p[n]["length"] for n in names], cols,
         f"Start to goal: route length (straight line {p2p['straight_line']:.1f})")
    bars(axes[0, 1], names, [p2p[n]["expanded"] for n in names], cols,
         "Start to goal: hexagons opened (less = less work)", "{:.0f}")

    rn = ["D* Lite (repair)", "A* (from scratch)", "Dijkstra (from scratch)"]
    ax = axes[0, 2]
    small = r["replanning_small"]
    for i, (case, label) in enumerate(((small, "1 new no-go hexagon"), (rep, "7 new no-go hexagons"))):
        for j, (n, col) in enumerate(zip(rn, [COLORS["D* Lite"], COLORS["A*"], COLORS["Dijkstra"]])):
            v = case[n]["expanded"]
            ax.bar(i * 4 + j, v, color=col, label=["D* Lite repair", "A* from scratch", "Dijkstra from scratch"][j]
                   if i == 0 else None)
            ax.text(i * 4 + j, v, str(v), ha="center", va="bottom", fontsize=9)
    ax.set_xticks([1, 5])
    ax.set_xticklabels(["1 new no-go hexagon", "7 new no-go hexagons"])
    ax.legend(fontsize=9)
    ax.set_title("Replanning mid-flight: hexagons opened")

    cn = ["Nearest neighbour", "NN + 2-opt", "NN + 2-opt + Or-opt",
          "Boustrophedon (lawnmower)", "Boustrophedon + 2-opt + Or-opt"]
    ax = axes[1, 0]
    bars(ax, ["NN", "NN+2opt", "NN+2opt+Or", "Lawnmower", "Lawnmower+2opt+Or"],
         [cov[n]["length"] for n in cn], ["#bbbbbb", "#9b5de5", "#7b2cbf", "#bbbbbb", "#2a9d8f"],
         f"Coverage path over {cov['waypoints']} hexagons: length")
    ax.axhline(cov["lower_bound"], color="k", linestyle="--", linewidth=1,
               label=f"lower bound {cov['lower_bound']:.1f} (one hexagon step per stop)")
    ax.legend(loc="upper left", fontsize=9)
    ax.set_ylim(0, max(cov[n]["length"] for n in cn) * 1.22)

    ax = axes[1, 1]
    labels = ["subzones,\ngo around", "subzones,\nfly over", "one tour split\nat recharges"]
    flights = [cov["Battery subzones (go around no-go)"], cov["Battery subzones (fly over no-go)"],
               cov["Battery: one tour split at recharges"]]
    for i, fl in enumerate(flights):
        bottom = 0
        for k, f in enumerate(fl):
            ax.bar(i, f["length"], bottom=bottom, color=FLIGHT_COLORS[k % len(FLIGHT_COLORS)], edgecolor="white")
            if f["length"] > 40:
                ax.text(i, bottom + f["length"] / 2, f"{f['waypoints']} hex", ha="center", va="center",
                        color="white", fontsize=9)
            bottom += f["length"]
        ax.text(i, bottom, f"{len(fl)} flights, {bottom:.0f}", ha="center", va="bottom", fontsize=9)
    ax.set_xticks(range(len(labels)))
    ax.set_xticklabels(labels)
    ax.set_title(f"Battery subzones ({cov['battery_limit']:.0f} per charge): total distance")

    ax = axes[1, 2]
    names_s = {"grid": ("grid search", "#2a9d8f"), "monte_carlo": ("Monte Carlo", "#1d3557"),
               "genetic": ("genetic algorithm", "#e63946")}
    for key, s in pl.get("searches", {}).items():
        label, col = names_s[key]
        ax.plot(range(1, len(s["history"]) + 1), s["history"], color=col, linewidth=2,
                label=f"{label}: {s['best_count']} (try {s['found_at']})")
    ax.axhline(pl["baseline"]["hexagons_in_one_path"], color="#999999", linestyle="--",
               label=f"original grid: {pl['baseline']['hexagons_in_one_path']}")
    ax.set_ylim(pl["baseline"]["hexagons_in_one_path"] - 6,
                max(s["best_count"] for s in pl.get("searches", {}).values()) + 3)
    ax.set_xlabel("grid placements tried")
    ax.set_ylabel("hexagons in one path")
    ax.legend(fontsize=9)
    ax.set_title("Grid placement search: shift and twist")

    fig.tight_layout()
    fig.savefig(path, dpi=110)
    return fig


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--results", default="results.json")
    parser.add_argument("--prefix", default="", help="added in front of the image names")
    args = parser.parse_args()
    if not os.path.exists(args.results):
        hp.run(out_json=args.results)
    with open(args.results) as f:
        data = json.load(f)
    hp.field_size = data["params"]["field_size"]
    plot_routes(data, args.prefix + "routes.png")
    plot_comparison(data, args.prefix + "comparison.png")
    if args.show:
        plt.show()
