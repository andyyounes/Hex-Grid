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
import numpy as np
from matplotlib.patches import Polygon

import hex_path_planning as hp

COLORS = {
    "Dijkstra": "#e63946", "A*": "#1d3557", "D* Lite": "#f4a261", "BFS": "#2a9d8f",
    "Greedy best-first": "#9b5de5", "tour": "#7b2cbf",
}
BACKGROUND = None        # path of the field image to show faintly under the honeycomb, if any
FLIGHT_COLORS = ["#e63946", "#2a9d8f", "#1d3557", "#f4a261", "#9b5de5", "#555555"]


def _slug(text, n=40):
    import re
    first = text.split("\n")[0].lower()
    first = re.sub(r"^\d+\.\s*", "", first)
    return re.sub(r"[^a-z0-9]+", "_", first).strip("_")[:n].rstrip("_")


def writable_path(path):
    """path itself, or the same name with the time added when an old file there can't be overwritten
    (on Windows: open in another program, synced by OneDrive, or made by an administrator terminal)."""
    if not os.path.exists(path):
        return path
    try:
        with open(path, "r+b"):
            return path
    except OSError:
        import time
        stem, ext = os.path.splitext(path)
        new = f"{stem}_{time.strftime('%H%M%S')}{ext}"
        print(f"  the old {os.path.basename(path)} can't be overwritten, so this one is saved as {os.path.basename(new)}")
        return new


def save_panels(fig, path, dpi=110, names=None):
    """Save every panel of fig as its own image in a charts/ folder next to path.

    routes.png -> charts/routes_1_<name>.png, charts/routes_2_<name>.png, ...
    Returns the list of (file name, panel title)."""
    folder = os.path.join(os.path.dirname(path) or ".", "charts")
    os.makedirs(folder, exist_ok=True)
    stem = os.path.splitext(os.path.basename(path))[0]
    caxes = [a for a in fig.axes if a.get_label() == "<colorbar>"]
    axes = [a for a in fig.axes if a.get_visible() and a.axison and a not in caxes]
    owner = {}
    for c in caxes:                               # a colorbar stays with the panel it belongs to
        cb = getattr(c, "_colorbar", None)
        parent = getattr(getattr(cb, "mappable", None), "axes", None)
        if parent not in axes:
            left = [a for a in axes if a.get_position().x0 <= c.get_position().x0]
            parent = max(left, key=lambda a: a.get_position().x0) if left else None
        owner.setdefault(parent, []).append(c)
    fig.canvas.draw()
    saved = []
    for i, ax in enumerate(axes):
        keep = [ax] + owner.get(ax, [])
        others = [a for a in fig.axes if a not in keep]
        state = [a.get_visible() for a in others]
        for a in others:
            a.set_visible(False)
        title = ax.get_title()
        label = names[i] if names and i < len(names) else _slug(title)
        name = f"{stem}_{i + 1}_{label}.png"
        renderer = fig.canvas.get_renderer()
        boxes = [a.get_tightbbox(renderer) for a in keep]
        from matplotlib.transforms import Bbox
        bbox = Bbox.union(boxes).transformed(fig.dpi_scale_trans.inverted())
        target = writable_path(os.path.join(folder, name))
        name = os.path.basename(target)
        fig.savefig(target, dpi=dpi, bbox_inches=bbox.padded(0.25))
        for a, v in zip(others, state):
            a.set_visible(v)
        saved.append((name, title.replace("\n", " ")))
    return saved


def draw_grid(ax, cells, rotation, fence):
    if BACKGROUND and os.path.exists(BACKGROUND):
        ax.imshow(plt.imread(BACKGROUND), extent=[0, hp.field_size, 0, hp.field_size], alpha=0.55, zorder=0)
    free_face = "none" if BACKGROUND else "white"
    for x, y, nogo in zip(cells["x"], cells["y"], cells["nogo"]):
        vx, vy = hp.hexagon_vertices(x, y, 0.98, rotation)
        ax.add_patch(Polygon(list(zip(vx, vy)), closed=True, facecolor="#8a8a8a" if nogo else free_face,
                             edgecolor="#b0b0b0", linewidth=0.6, alpha=0.85 if nogo else 1.0))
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
    save_panels(fig, path, names=["before", "after", "start_to_goal", "replanning", "battery", "fly_over"])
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
    save_panels(fig, path, names=["route_length", "hexagons_opened", "replanning", "coverage", "battery", "placement_search"])
    return fig


def plot_soft(data, path="soft_no_go.png"):
    """Risk map with the A* routes for each lambda, and the distance / risk trade-off."""
    r = data["results"]
    if "risk" not in r:
        return None
    nodes, cells, fence, rot = data["nodes"], data["cells"], data["fence"], data["params"]["rotation"]
    lams = r["risk"]["lambdas"]
    fig, axes = plt.subplots(1, 2, figsize=(16, 7.5))
    ax = axes[0]
    ax.imshow(data["risk_grid"], extent=[0, hp.field_size, 0, hp.field_size], cmap="Greens", vmin=0, vmax=1, alpha=0.8)
    for x, y, nogo in zip(cells["x"], cells["y"], cells["nogo"]):
        vx, vy = hp.hexagon_vertices(x, y, 0.98, rot)
        ax.add_patch(Polygon(list(zip(vx, vy)), closed=True, facecolor="#8a8a8a" if nogo else "none",
                             edgecolor="#c8c8c8", linewidth=0.5))
    ax.plot(list(fence["x"]) + [fence["x"][0]], list(fence["y"]) + [fence["y"][0]], "k-", linewidth=1.5)
    cols = {"0": "#e63946", "1": "#f4a261", "3": "#2a9d8f", "10": "#1d3557"}
    for lam, m in lams.items():
        draw_path(ax, nodes, m["path"], cols.get(lam, "k"), 3, label=f"lambda {lam}: {m['length']:.1f} long, risk {m['exposure']:.1f}")
    s, g = r["field"]["start"], r["field"]["goal"]
    ax.plot(nodes["x"][s], nodes["y"][s], "o", color="#00aa00", markersize=9)
    ax.plot(nodes["x"][g], nodes["y"][g], "ko", markersize=9)
    ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])
    ax.set_xlim(0, hp.field_size); ax.set_ylim(0, hp.field_size)
    ax.legend(loc="lower right", fontsize=9)
    ax.set_title("Soft no-go cost (green = risk), grey = hard no-go")

    ax = axes[1]
    xs = [m["length"] for m in lams.values()]
    ys = [m["exposure"] for m in lams.values()]
    ax.plot(xs, ys, "-o", color="#1d3557")
    for lam, m in lams.items():
        ax.annotate(f"lambda {lam}", (m["length"], m["exposure"]), textcoords="offset points", xytext=(6, 6))
    ax.set_xlabel("route length")
    ax.set_ylabel("risk exposure (sum of length x risk)")
    ax.set_title("Trade-off: a little more distance buys a lot less risk")
    fig.tight_layout()
    save_panels(fig, path, names=["routes", "trade_off"])
    return fig


def plot_energy(data, path="energy_turns.png"):
    """Energy = length + beta x turning, before and after energy-aware 2-opt."""
    r = data["results"]
    en = r["energy"]
    names = [k for k in en if k != "beta"]
    nodes, cells, fence, rot = data["nodes"], data["cells"], data["fence"], data["params"]["rotation"]
    fig, axes = plt.subplots(1, 3, figsize=(21, 7))
    short = {"Shortest path (NN + 2-opt + Or-opt)": "shortest path", "Lawnmower + 2-opt + Or-opt": "lawnmower+2opt+Or",
             "Lawnmower rows": "lawnmower rows"}
    for j, (key, title) in enumerate((("energy", "Energy (length + turning cost)"), ("turning_deg", "Total turning (degrees)"))):
        ax = axes[j]
        b0 = [en[n]["before"][key] for n in names]
        b1 = [en[n]["energy 2-opt"][key] for n in names]
        idx = np.arange(len(names))
        ax.bar(idx - 0.2, b0, 0.4, color="#bbbbbb", label="before")
        ax.bar(idx + 0.2, b1, 0.4, color="#2a9d8f", label="after energy 2-opt")
        for i in idx:
            ax.text(i - 0.2, b0[i], f"{b0[i]:.0f}", ha="center", va="bottom", fontsize=9)
            ax.text(i + 0.2, b1[i], f"{b1[i]:.0f}", ha="center", va="bottom", fontsize=9)
        ax.set_xticks(idx)
        ax.set_xticklabels([short.get(n, n) for n in names])
        ax.set_title(title)
        ax.legend(fontsize=9)
    best = min(names, key=lambda n: en[n]["energy 2-opt"]["energy"])
    ax = axes[2]
    draw_grid(ax, cells, rot, fence)
    b = en[best]["energy 2-opt"]
    draw_path(ax, nodes, b["route"], "#2a9d8f", 2)
    ax.plot(nodes["x"], nodes["y"], "k.", markersize=3)
    ax.set_title(f"Lowest energy: {short.get(best, best)} + energy 2-opt\n"
                 f"length {b['length']:.1f}, turning {b['turning_deg']:.0f} deg, {b['turns']} turns")
    fig.tight_layout()
    save_panels(fig, path, names=["energy", "turning", "lowest_energy_path"])
    return fig


def plot_emergency(data, path="emergency_stops.png"):
    """Safe landing hexagons and the energy-based flights with a 20% emergency reserve."""
    r = data["results"]
    em = r.get("emergency")
    if not em:
        return None
    nodes, cells, fence, rot = data["nodes"], data["cells"], data["fence"], data["params"]["rotation"]
    fig, axes = plt.subplots(1, 2, figsize=(17, 7.5))
    ax = axes[0]
    draw_grid(ax, cells, rot, fence)
    for u in em["safe_landing"]:
        vx, vy = hp.hexagon_vertices(nodes["x"][u], nodes["y"][u], 0.9, rot)
        ax.add_patch(Polygon(list(zip(vx, vy)), closed=True, facecolor="#2a9d8f", alpha=0.35, edgecolor="none"))
    for k, f in enumerate(em["flights_reserve_20"]):
        draw_path(ax, nodes, f["route"], FLIGHT_COLORS[k % len(FLIGHT_COLORS)], 1.8)
    base = r["coverage"]["base"]
    ax.plot(nodes["x"][base], nodes["y"][base], "k*", markersize=16)
    v = em["lowest-energy path"]
    ax.set_title(f"Safe landing hexagons (green) and flights with a 20% reserve\n"
                 f"{len(em['safe_landing'])} safe hexagons; worst distance to one {v['worst_to_safe']:.1f}, "
                 f"{100 * v['stops_next_to_safe']:.0f}% of the route within one hexagon")
    ax = axes[1]
    labels = ["distance only\n(sweep)", "energy,\nno reserve", "energy,\n20% reserve"]
    counts = [len(r["coverage"]["Battery subzones (go around no-go)"]), len(em["flights_reserve_0"]),
              len(em["flights_reserve_20"])]
    b = ax.bar(range(3), counts, color=["#bbbbbb", "#2a9d8f", "#1d3557"])
    for rect, c in zip(b, counts):
        ax.text(rect.get_x() + rect.get_width() / 2, rect.get_height(), str(c), ha="center", va="bottom")
    ax.set_xticks(range(3))
    ax.set_xticklabels(labels)
    ax.set_ylabel("flights (battery charges)")
    ax.set_title(f"Flights needed with battery {em['battery_limit']:.0f}")
    fig.tight_layout()
    save_panels(fig, path, names=["safe_landing", "flights"])
    plt.close(fig)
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
    plot_soft(data, args.prefix + "soft_no_go.png")
    plot_energy(data, args.prefix + "energy_turns.png")
    plot_emergency(data, args.prefix + "emergency_stops.png")
    if args.show:
        plt.show()
