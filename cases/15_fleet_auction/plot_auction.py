"""Charts for case 15. Run from the repository root after auction.py."""
import json
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, ROOT)
import hex_path_planning as hp  # noqa: E402
import plot_results as pr  # noqa: E402

class _Cycle(list):
    def __getitem__(self, i):
        return list.__getitem__(self, i % len(self)) if isinstance(i, int) else list.__getitem__(self, i)


COLORS = _Cycle(["#e63946", "#1d3557", "#2a9d8f", "#f4a261", "#9b5de5", "#8d6e63", "#00b4d8", "#555555"])
METHOD = {"zones": "zones (50/50 split)", "lpt": "central (LPT)", "auction": "auction",
          "zones+auction": "zones + auction"}
MCOL = {"zones": "#e63946", "lpt": "#1d3557", "auction": "#2a9d8f", "zones+auction": "#f4a261"}
CASES = {"test_field": "01_test_field", "real_field": "02_real_field"}
OUT = os.path.join(HERE, "out", "kinematic")


def load(field, k, method, tag):
    with open(os.path.join(OUT, f"{field}_{k}_{method}_{tag}.json")) as f:
        return json.load(f)


def field_map(ax, field, r, rotation):
    """Her field image underneath, each hexagon coloured by the drone that photographed it."""
    d = json.load(open(os.path.join(ROOT, "cases", CASES[field], "results.json")))
    size = d["params"]["field_size"]
    hp.field_size = size
    bg = os.path.join(ROOT, "cases", CASES[field], "results_field.png")
    if os.path.exists(bg):
        ax.imshow(plt.imread(bg), extent=[0, size, 0, size], alpha=0.55, zorder=0)
    for x, y, nogo in zip(d["cells"]["x"], d["cells"]["y"], d["cells"]["nogo"]):
        if nogo and not os.path.exists(bg):                     # real field: its no-go hexagons in grey
            vx, vy = hp.hexagon_vertices(x, y, 0.98, d["params"]["rotation"])
            ax.add_patch(Polygon(list(zip(vx, vy)), closed=True, facecolor="#8a8a8a", alpha=0.6,
                                 edgecolor="none"))
    fx, fy = d["fence"]["x"], d["fence"]["y"]
    ax.plot(list(fx) + [fx[0]], list(fy) + [fy[0]], "k-", linewidth=1.5)
    scale = 0.25
    to_u = lambda m: np.asarray(m, float) / scale + size / 2
    owner = {int(n): v for n, v in r["owner"].items()}
    for n, (x, y) in r["points"].items():
        n = int(n)
        u, v = to_u(x), to_u(y)
        vx, vy = hp.hexagon_vertices(u, v, 0.98, rotation)
        if n in owner:
            ax.add_patch(Polygon(list(zip(vx, vy)), closed=True, facecolor=COLORS[owner[n]], alpha=0.75,
                                 edgecolor="white", linewidth=0.5))
        else:
            ax.add_patch(Polygon(list(zip(vx, vy)), closed=True, facecolor="#dddddd", alpha=0.9,
                                 edgecolor="#555555", linewidth=0.5, hatch="xx"))
    for i, (x, y) in enumerate(r["pads"]):
        ax.plot(to_u(x), to_u(y), "s", color=COLORS[i], markersize=9, markeredgecolor="black")
    for ev in r["events"]:
        if "xy" in ev:
            ax.plot(to_u(ev["xy"][0]), to_u(ev["xy"][1]), "X", color="black", markersize=16,
                    markeredgecolor="white")
    for i in range(r["drones"]):
        ax.plot([], [], "s", color=COLORS[i], label=f"drone {i + 1}")
    if r["missed"]:
        ax.add_patch(Polygon([[0, 0]], facecolor="#dddddd", edgecolor="#555555", hatch="xx", label="missed"))
    if any("xy" in ev for ev in r["events"]):
        ax.plot([], [], "X", color="black", markersize=10, label="fault")
    ax.legend(loc="lower right", fontsize=9)
    ax.set_aspect("equal")
    ax.set_xlim(0, size)
    ax.set_ylim(0, size)
    ax.set_xticks([])
    ax.set_yticks([])


def gantt(ax, r):
    k = r["drones"]
    for d in range(k):
        for name, a, b in r["flown"][str(d)]:
            rest = name.startswith("rest of")
            ax.barh(d, (b - a) / 60, left=a / 60, height=0.55, color=COLORS[d], alpha=0.55 if rest else 1.0,
                    edgecolor="black" if rest else "white", hatch="//" if rest else None)
            ax.text((a + b) / 120, d, name.replace("flight ", "").replace("rest of ", "r"), ha="center",
                    va="center", color="white", fontsize=8)
    survey = r["events"][0]["t"] if r["events"] else 0
    ax.barh(0, survey / 60, left=0, height=0.55, color="#999999")
    ax.text(survey / 120, 0, "photo\n+ plan", ha="center", va="center", fontsize=7, color="white")
    for ev in r["events"]:
        if "xy" in ev:
            ax.axvline(ev["t"] / 60, color="black", linestyle="--", linewidth=1)
    ax.set_yticks(range(k), [f"drone {d + 1}" for d in range(k)])
    ax.invert_yaxis()
    ax.set_xlabel("time (min); numbers are flights, r = rest of a flight; gaps are battery swaps")


def trajectory(r, out_dir, stem):
    """Top view over the field and 3D view of every drone's path in one run. Returns the file names."""
    field = r["field"]
    log = np.array(r["log"], float)
    k = r["drones"]
    P = log[:, 1:].reshape(len(log), k, 3)
    survey = np.array(r.get("survey_log") or [], float)
    folder = os.path.join(out_dir, "charts")
    os.makedirs(folder, exist_ok=True)
    d = json.load(open(os.path.join(ROOT, "cases", CASES[field], "results.json")))
    size = d["params"]["field_size"]
    to_u = lambda m: np.asarray(m, float) / 0.25 + size / 2
    rot = r.get("rotation", 0.0)
    fig, ax = plt.subplots(figsize=(10, 9))
    field_map(ax, field, r, rot)
    for p_ in ax.patches:                                   # hexagons faint, so the paths stand out
        p_.set_alpha(0.25)
    if len(survey):
        ax.plot(to_u(survey[:, 1]), to_u(survey[:, 2]), "-", color="#7b2cbf", linewidth=1.5,
                label="drone 1 survey")
    for i in range(k):
        air = P[:, i, 2] > 0.3
        ax.plot(np.where(air, to_u(P[:, i, 0]), np.nan), np.where(air, to_u(P[:, i, 1]), np.nan), "-",
                color=COLORS[i], linewidth=1.3, label=f"drone {i + 1} ({r['alts'][i]:.1f} m)")
    lo = min(0.0, np.nanmin(to_u(P[:, :, 0])) - 2, np.nanmin(to_u(P[:, :, 1])) - 2)
    hi = max(size, np.nanmax(to_u(P[:, :, 0])) + 2, np.nanmax(to_u(P[:, :, 1])) + 2)
    ax.set_xlim(lo, hi)
    ax.set_ylim(lo, hi)
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=9)
    flown = [float(np.sum(np.linalg.norm(np.diff(P[:, i], axis=0), axis=1))) for i in range(k)]
    ax.set_title(f"Paths from above: {r['method']}, {k} drones, {r['visited']} of {r['hexagons']} hexagons\n"
                 f"flown {', '.join(f'{f:.0f}' for f in flown)} m, done in {r['time_s'] / 60:.1f} min")
    target = pr.writable_path(os.path.join(folder, f"{stem}_trajectory_top.png"))
    a = os.path.basename(target)
    fig.savefig(target, dpi=110, bbox_inches="tight")
    plt.close(fig)

    fig = plt.figure(figsize=(10, 8))
    ax3 = fig.add_subplot(1, 1, 1, projection="3d")
    fx, fy = (np.array(d["fence"]["x"]) - size / 2) * 0.25, (np.array(d["fence"]["y"]) - size / 2) * 0.25
    ax3.plot(np.r_[fx, fx[0]], np.r_[fy, fy[0]], 0, "k-", linewidth=1)
    if len(survey):
        ax3.plot(survey[:, 1], survey[:, 2], survey[:, 3], "-", color="#7b2cbf", linewidth=1.3)
    for i in range(k):
        ax3.plot(P[:, i, 0], P[:, i, 1], P[:, i, 2], "-", color=COLORS[i], linewidth=1.0)
    ax3.set_xlabel("x (m)")
    ax3.set_ylabel("y (m)")
    ax3.set_zlabel("height (m)")
    ax3.view_init(elev=28, azim=-60)
    ax3.set_title("Paths in 3D: one height per drone, climbs and landings above the pads")
    target = pr.writable_path(os.path.join(folder, f"{stem}_trajectory_3d.png"))
    b = os.path.basename(target)
    fig.savefig(target, dpi=110, bbox_inches="tight")
    plt.close(fig)
    return [a, b]


def main():
    fields = ["test_field", "real_field"]
    rot = {f: json.load(open(os.path.join(ROOT, "cases", "14_onsite_planning", "out", "simulate",
                                          f"plan_{f}.json")))["placement"]["rotation"] for f in fields}
    k = 3
    for field in fields:
        fig, axes = plt.subplots(1, 4, figsize=(32, 8))
        for ax, m in zip(axes, list(METHOD)):
            r = load(field, k, m, "fault")
            field_map(ax, field, r, rot[field])
            ev = next(e for e in r["events"] if "xy" in e)
            ax.set_title(f"{METHOD[m]}: drone {ev['drone'] + 1} has a fault at {ev['t'] / 60:.1f} min\n"
                         f"{r['visited']} of {r['hexagons']} hexagons photographed, done in {r['time_s'] / 60:.1f} min")
        fig.tight_layout()
        pr.save_panels(fig, os.path.join(OUT, f"fault_map_{field}.png"), names=[m.replace("+", "_") for m in METHOD])
        plt.close(fig)

        fig, axes = plt.subplots(4, 1, figsize=(13, 13))
        for ax, m in zip(axes, list(METHOD)):
            r = load(field, k, m, "fault")
            gantt(ax, r)
            ax.set_title(f"{METHOD[m]}: {r['visited']} of {r['hexagons']} hexagons, {r['time_s'] / 60:.1f} min"
                         + (", drone 2's unfinished work re-auctioned" if "auction" in m else
                            ", drone 2's unfinished work is missed"))
        fig.tight_layout()
        pr.save_panels(fig, os.path.join(OUT, f"fault_schedule_{field}.png"), names=[m.replace("+", "_") for m in METHOD])
        plt.close(fig)

        fig, axes = plt.subplots(1, 2, figsize=(18, 9))
        for ax, m in zip(axes, ["auction", "zones+auction"]):
            r = load(field, k, m, "ok")
            field_map(ax, field, r, rot[field])
            ax.set_title(f"{METHOD[m].capitalize()}, no fault: each drone's share of the field\n"
                         f"{r['visited']} hexagons in {r['time_s'] / 60:.1f} min")
        fig.tight_layout()
        pr.save_panels(fig, os.path.join(OUT, f"shares_{field}.png"), names=["auction", "zones_auction"])
        plt.close(fig)

    for field in fields:
        for m in ("auction", "zones+auction"):
            for tag in ("ok", "fault"):
                r = load(field, k, m, tag)
                r["rotation"] = rot[field]
                trajectory(r, OUT, f"{field}_{k}_{m}_{tag}")

    summary = json.load(open(os.path.join(OUT, "summary.json")))
    fig, axes = plt.subplots(1, 2, figsize=(18, 7.5))
    w = 0.2
    for ax, what in zip(axes, ["time", "coverage"]):
        groups = [(f, kk) for f in fields for kk in (2, 3)]
        for j, m in enumerate(METHOD):
            for t_i, fault in enumerate([None, 2]):
                vals = []
                for f, kk in groups:
                    r = next(x for x in summary if x["field"] == f and x["drones"] == kk and x["method"] == m
                             and x["fault"] == fault)
                    vals.append(r["time_s"] / 60 if what == "time" else 100 * r["coverage"])
                xs = np.arange(len(groups)) + (j - 1.5) * 0.22 + (t_i - 0.5) * 0.1
                ax.bar(xs, vals, 0.1, color=MCOL[m], alpha=1.0 if fault is None else 0.5,
                       hatch=None if fault is None else "//", edgecolor="white",
                       label=f"{METHOD[m]}, {'no fault' if fault is None else 'drone 2 fault'}")
        ax.set_xticks(range(len(groups)), [f"{f.replace('_', ' ')}, {kk} drones" for f, kk in groups])
        if what == "time":
            ax.set_ylabel("mission time (min), photo and planning included")
            ax.set_title("Mission time: the auctions finish the work of a broken drone,\nso they take longer than the plans that drop it")
        else:
            ax.set_ylabel("hexagons photographed (%)")
            ax.set_ylim(0, 105)
            ax.set_title("Coverage: only the two plans with an auction still photograph every hexagon\nwhen drone 2 breaks part-way")
        ax.legend(fontsize=9, loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=4, frameon=False)
    fig.tight_layout()
    pr.save_panels(fig, os.path.join(OUT, "compare.png"), names=["time", "coverage"])
    plt.close(fig)


if __name__ == "__main__":
    main()
