"""Charts for case 17: a map per scenario (who photographed what, and what happened) and the comparisons."""
import json
import math
import os
import sys

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import RegularPolygon, Circle  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out", "kinematic")
CH = os.path.join(HERE, "charts")
COLORS = ["#e0464e", "#2f3f6b", "#2ba39a", "#f2a05c", "#9b5de5", "#8d6e63", "#00b4d8", "#6c757d"]
GREY = "#9a9a9a"


def load(field, name, tag):
    p = os.path.join(OUT, f"{field}_{name}_{tag}.json")
    return json.load(open(p)) if os.path.exists(p) else None


def hexmap(ax, r, title):
    pts = {int(k): v for k, v in r["points"].items()}
    P = np.array(list(pts.values()))
    d = np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1])
    np.fill_diagonal(d, np.inf)
    rad = float(np.min(d)) / math.sqrt(3)
    rot = math.radians(r.get("rotation", 0.0)) + math.pi / 6
    owner = {int(k): v for k, v in r["owner"].items()}
    for n, (x, y) in pts.items():
        o = owner.get(n)
        fc = COLORS[o % len(COLORS)] if o is not None else "white"
        ax.add_patch(RegularPolygon((x, y), 6, radius=rad * 0.98, orientation=rot, facecolor=fc,
                                    alpha=0.45 if o is not None else 1.0, edgecolor="#cccccc", lw=0.4))
    for i, (x, y) in enumerate(r["pads"]):
        ax.plot(x, y, "s", color=COLORS[i % len(COLORS)], ms=6, mec="black", mew=0.4)
    ax.set_aspect("equal")
    ax.autoscale_view()
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_title(title, fontsize=10)
    return rad


def legend_drones(ax, k):
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color=COLORS[i % len(COLORS)], alpha=0.6, label=f"drone {i + 1}") for i in range(k)],
              loc="lower left", fontsize=7, ncol=min(k, 5), frameon=False)


def save(fig, name):
    os.makedirs(CH, exist_ok=True)
    fig.tight_layout()
    fig.savefig(os.path.join(CH, name), dpi=130)
    plt.close(fig)


def tractor(field):
    for tag in ("baseline", "coordinated"):
        r = load(field, "tractor", tag)
        if r is None:
            return
        s = r["scenario"]
        fig, ax = plt.subplots(figsize=(6.4, 6))
        rad = hexmap(ax, r, f"Tractor, {tag}: {r['time_s'] / 60:.1f} min, "
                            f"{s['photos_with_tractor']} photos with the tractor in them")
        tr = np.array([p[1:] for p in s["track"]])
        if len(tr):
            ax.plot(tr[:, 0], tr[:, 1], "-", color="#e07b00", lw=3, alpha=0.8, label="tractor's path")
            ax.add_patch(Circle(tr[len(tr) // 2], 0.7, fill=False, ec="#e07b00", lw=2))
        rev = s.get("revisit") or {}
        if rev:
            ax.plot([], [], " ", label=f"{s['skipped_then_revisited']} hexagons skipped, revisited by drone {rev['drone']}")
        ax.legend(loc="upper right", fontsize=7)
        save(fig, f"{field}_tractor_{tag}.png")


def battery(field):
    for tag in ("baseline", "coordinated"):
        r = load(field, "battery", tag)
        if r is None:
            return
        s = r["scenario"]
        tr = s.get("trigger") or {}
        fig, ax = plt.subplots(figsize=(6.4, 6))
        hexmap(ax, r, f"Tired battery, {s['policy']}: drone 2 {tr.get('action', '')}")
        log = np.array(r["log"])
        if len(log):
            x, y = log[:, 1 + 3 * 1], log[:, 2 + 3 * 1]
            ax.plot(x, y, "-", color=COLORS[1], lw=0.8)
        if s.get("landed_at"):
            ax.plot(*s["landed_at"], "X", color="black", ms=12, label="landed here, waiting to be picked up")
            ax.legend(loc="upper right", fontsize=7)
        save(fig, f"{field}_battery_{tag}.png")


def hotspots(field):
    for tag in ("baseline", "coordinated"):
        r = load(field, "hotspots", tag)
        if r is None:
            return
        s = r["scenario"]
        pts = {int(k): v for k, v in r["points"].items()}
        fig, ax = plt.subplots(figsize=(6.4, 6))
        t = s.get("all_hotspots_photographed_s")
        hexmap(ax, r, f"Hotspots first, {tag}: all hotspots photographed after {t / 60:.1f} min")
        for patch in s["hotspots"]:
            xy = np.array([pts[n] for n in patch if n in pts])
            ax.add_patch(Circle(xy.mean(0), 1.0, fill=False, ec="#d00000", lw=2))
        ax.plot([], [], "o", mfc="none", mec="#d00000", label="hotspot marked by the farmer")
        ax.legend(loc="upper right", fontsize=7)
        save(fig, f"{field}_hotspots_{tag}.png")


def charger(field):
    for tag in ("baseline", "coordinated"):
        r = load(field, "charger", tag)
        if r is None:
            return
        s = r["scenario"]
        k = r["drones"]
        fig, ax = plt.subplots(figsize=(9, 0.5 * k + 1.6))
        for d, flights in r["flown"].items():
            for name, a, b in flights:
                ax.barh(int(d), (b - a) / 60, left=a / 60, color="#3b7dd8", height=0.6)
        for d, p, arr, st, end in s["charges"]:
            ax.barh(d, (st - arr) / 60, left=arr / 60, color="#d0d0d0", height=0.6)
            ax.barh(d, (end - st) / 60, left=st / 60, color="#e8a33d", height=0.6)
        ax.set_yticks(range(k))
        ax.set_yticklabels([f"drone {d + 1}" for d in range(k)])
        ax.invert_yaxis()
        ax.set_xlabel("time (min)")
        ax.set_title(f"One charger, {k} drones ({s['policy']}): {r['time_s'] / 60:.1f} min", fontsize=10)
        from matplotlib.patches import Patch
        ax.legend(handles=[Patch(color="#3b7dd8", label="flying"), Patch(color="#e8a33d", label="charging"),
                           Patch(color="#d0d0d0", label="waiting for the charger")], fontsize=7, loc="lower right")
        save(fig, f"{field}_charger_{tag}.png")


def wind(field):
    for tag in ("baseline", "coordinated"):
        r = load(field, "wind", tag)
        if r is None:
            return
        s = r["scenario"]
        fig, ax = plt.subplots(figsize=(6.4, 6))
        over = len(s.get("flights_into_reserve", []))
        hexmap(ax, r, f"Wind rises, {tag}: {over} flights into the 20% reserve")
        w = np.array(s["wind_end_mps"])
        xl, yl = ax.get_xlim(), ax.get_ylim()
        ax.annotate("", xy=(xl[0] + 1 + 4 * w[0], yl[1] - 1 + 4 * w[1]), xytext=(xl[0] + 1, yl[1] - 1),
                    arrowprops=dict(arrowstyle="->", lw=2, color="#0077b6"))
        ax.text(xl[0] + 1, yl[1] - 0.4, f"wind {np.linalg.norm(w):.2f} m/s", fontsize=8, color="#0077b6")
        save(fig, f"{field}_wind_{tag}.png")


def radio(field):
    r = load(field, "radio", "coordinated")
    if r is None:
        return
    fig, ax = plt.subplots(figsize=(6.4, 6))
    s = r["scenario"]
    hexmap(ax, r, f"Radio range {s['range_m']} m: everyone knew after {s['all_know_after_s']} s, "
                  f"shared out after {s['assigned_after_s']} s")
    save(fig, f"{field}_radio.png")


def compare(fields):
    rows = []
    for field in fields:
        for name, metric, label in (("tractor", lambda r: r["scenario"]["photos_with_tractor"], "photos with the tractor in them"),
                                    ("charger", lambda r: r["time_s"] / 60, "mission time (min)"),
                                    ("wind", lambda r: len(r["scenario"]["flights_into_reserve"]), "flights into the reserve"),
                                    ("hotspots", lambda r: (r["scenario"]["all_hotspots_photographed_s"] or 0) / 60,
                                     "min until every hotspot is photographed")):
            b, c = load(field, name, "baseline"), load(field, name, "coordinated")
            if b and c:
                rows.append((field, name, label, metric(b), metric(c)))
    if not rows:
        return
    fig, axes = plt.subplots(1, len(rows), figsize=(2.3 * len(rows), 3.4))
    axes = np.atleast_1d(axes)
    for ax, (field, name, label, b, c) in zip(axes, rows):
        ax.bar([0, 1], [b, c], color=["#bbbbbb", "#2ba39a"])
        ax.set_xticks([0, 1])
        ax.set_xticklabels(["baseline", "coordinated"], fontsize=7)
        ax.set_title(f"{name}\n{field.replace('_', ' ')}", fontsize=8)
        ax.set_ylabel(label, fontsize=7)
        for x, v in zip([0, 1], [b, c]):
            ax.text(x, v, f"{v:.1f}" if isinstance(v, float) else str(v), ha="center", va="bottom", fontsize=7)
    save(fig, "compare.png")


def dusk(fields):
    p = os.path.join(OUT, "summary.json")
    if not os.path.exists(p):
        return
    s = json.load(open(p))
    for field in fields:
        rows = s.get(f"{field}_dusk")
        if not rows:
            continue
        labels = [f"{r['light']:.2f}" + (" + glare" if r.get("glare") else "") for r in rows]
        one = [r["one drone"].get("found") or 0 for r in rows]
        two = [r["two drones merged"].get("found") or 0 for r in rows]
        tot = max(r["one drone"].get("total") or 0 for r in rows)
        fig, ax = plt.subplots(figsize=(7, 3.4))
        x = np.arange(len(rows))
        ax.bar(x - 0.2, one, 0.4, label="one drone's photo", color="#bbbbbb")
        ax.bar(x + 0.2, two, 0.4, label="two drones' photos merged", color="#2ba39a")
        ax.axhline(tot, color="black", lw=0.8, ls="--")
        ax.set_xticks(x)
        ax.set_xticklabels(labels, fontsize=8)
        ax.set_xlabel("light (1 = day)")
        ax.set_ylabel(f"no-go hexagons found (of {tot})")
        ax.set_title(f"Dusk, {field.replace('_', ' ')}", fontsize=10)
        ax.legend(fontsize=8)
        save(fig, f"{field}_dusk.png")


if __name__ == "__main__":
    fields = sys.argv[1:] or ["test_field", "real_field"]
    for f in fields:
        tractor(f)
        battery(f)
        hotspots(f)
        charger(f)
        wind(f)
        radio(f)
    compare(fields)
    dusk(fields)
    print("charts in", CH)
