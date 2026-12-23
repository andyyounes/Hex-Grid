"""Charts for cases 5-10. Run from the repository root after each case's script:  python cases/plot_new_cases.py"""
import json
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)
import hex_path_planning as hp  # noqa: E402
import plot_results as pr  # noqa: E402

CASES = os.path.join(ROOT, "cases")
HEATMAP = os.path.join(CASES, "02_real_field", "segmentation_heatmap.jpg")
TEST_BG = os.path.join(CASES, "01_test_field", "results_field.png")
TAG = {"Test field": "test_field", "Real field": "real_field"}
C1, C2, GREY = "#2a9d8f", "#e63946", "#9a9a9a"


def load_json(case):
    p = os.path.join(CASES, case, "results.json")
    return json.load(open(p)) if os.path.exists(p) else None


def field(label):
    if label == "Test field":
        hp.field_size = 60
        img, valid, (fx, fy) = hp.make_reference_field()
        mask, *_ = hp.segment_field(img, valid)
        pr.BACKGROUND = TEST_BG
    else:
        hp.field_size = 80
        no_go, valid = hp.mask_from_heatmap(HEATMAP)
        mask = no_go | ~valid
        fx, fy = hp.fence_from_valid(valid)
        pr.BACKGROUND = None
    return mask, fx, fy


def grid_map(ax, mask, fx, fy, sx, sy, rot, title):
    g = hp.build_waypoint_graph(mask, fx, fy, sx, sy, rot)
    cells = {"x": g["all_x"], "y": g["all_y"], "nogo": g["all_nogo"]}
    pr.draw_grid(ax, cells, rot, {"x": list(fx), "y": list(fy)})
    ax.set_title(title)
    return g


def save(fig, case, name, names):
    fig.tight_layout()
    pr.save_panels(fig, os.path.join(CASES, case, name), names=names)
    plt.close(fig)


def case5():
    d = load_json("05_exact_solver")
    if not d:
        return
    for label, r in d.items():
        fig, axes = plt.subplots(1, 2, figsize=(14, 5.5))
        w = r["windows"]
        ax = axes[0]
        xs = [f"{v['hexagons']}" for v in w]
        ax.bar(xs, [v["gap_percent"] for v in w], color=C1)
        for i, v in enumerate(w):
            ax.text(i, v["gap_percent"] + 0.05, f"{v['gap_percent']:.1f}%", ha="center")
        ax.set_xlabel("hexagons in the window")
        ax.set_ylabel("heuristic above the proven optimum (%)")
        ax.set_title(f"{label}: heuristic vs exact ILP on windows")
        ax = axes[1]
        f = r.get("full")
        if f:
            case = "01_test_field" if label == "Test field" else "02_real_field"
            planner = load_json(case)["results"]["coverage"]["best"]["length"]
            names = ["simple bound\n(one step per hexagon)", "Held-Karp bound\n(LP, proven)"]
            vals = [f["simple_bound"], f["held_karp"]]
            cols = [GREY, GREY]
            if f["ilp_status"] == "Optimal":
                names.append("exact optimum\n(ILP)")
                vals.append(f["ilp_candidate"])
                cols.append(C1)
            names.append("planner's tour\n(cases 1-2)")
            vals.append(planner)
            cols.append(C2)
            ax.bar(names, vals, color=cols)
            for i, v in enumerate(vals):
                ax.text(i, v + 5, f"{v:.1f}", ha="center")
            ax.set_ylim(min(vals) * 0.9, max(vals) * 1.04)
            ax.set_ylabel("tour length")
            ax.set_title(f"{label}: full field, {f['hexagons']} hexagons")
        save(fig, "05_exact_solver", f"{TAG[label]}_exact.png", ["windows", "full_field"])


def case6():
    d = load_json("06_mission_placement")
    if not d:
        return
    for label, r in d.items():
        mask, fx, fy = field(label)
        cc, mc = r["count_choice"], r["mission_choice"]
        fig, axes = plt.subplots(1, 3, figsize=(20, 6.5))
        grid_map(axes[0], mask, fx, fy, cc["shift_x"], cc["shift_y"], cc["rotation"],
                 f"Most hexagons: {cc['hexagons']} hexagons, {cc['flights']} flights\n"
                 f"twist {cc['rotation']:.1f}, flight energy {cc['flight_energy']:.0f}")
        grid_map(axes[1], mask, fx, fy, mc["shift_x"], mc["shift_y"], mc["rotation"],
                 f"Chosen by the mission: {mc['hexagons']} hexagons, {mc['flights']} flights\n"
                 f"twist {mc['rotation']:.1f}, flight energy {mc['flight_energy']:.0f}")
        ax = axes[2]
        pl = r["planned"]
        sc = ax.scatter([p["hexagons"] for p in pl], [p["flight_energy"] for p in pl],
                        c=[p["flights"] for p in pl], cmap="viridis", s=40)
        plt.colorbar(sc, ax=ax, label="flights (20% reserve)")
        ax.scatter([cc["hexagons"]], [cc["flight_energy"]], s=220, facecolors="none", edgecolors=C2, linewidths=2,
                   label="most hexagons (cases 1-2)")
        ax.scatter([mc["hexagons"]], [mc["flight_energy"]], s=220, marker="*", color=C1, label="chosen by the mission")
        ax.set_xlabel("hexagons in one path")
        ax.set_ylabel("energy of all flights")
        ax.set_title(f"{label}: every placement within {r['slack']} hexagons of the best count")
        ax.legend()
        save(fig, "06_mission_placement", f"{TAG[label]}_mission.png", ["most_hexagons", "mission_choice", "placements"])


def case7():
    d = load_json("07_uncertainty")
    if not d:
        return
    for label, r in d.items():
        field(label)
        fig, axes = plt.subplots(1, 2, figsize=(15, 6.5))
        ax = axes[0]
        th = r["thresholds"]
        taus = sorted(th, key=float)
        ex = [th[t]["expected_entries"] for t in taus]
        hx = [th[t]["hexagons"] for t in taus]
        ax.plot(ex, hx, "o-", color=C1, label="threshold tau on p")
        for t, e, h in zip(taus, ex, hx):
            ax.annotate(f"tau {t}", (e, h), textcoords="offset points", xytext=(6, -10), fontsize=8)
        hr = r["hard_rule"]
        ax.scatter([hr["expected_entries"]], [hr["hexagons"]], s=160, marker="s", color=C2, label="hard 30% rule")
        ax.set_xscale("symlog", linthresh=1)
        ax.set_xlabel("expected stops on no-go ground, E(tau)")
        ax.set_ylabel("hexagons visited")
        ax.set_title(f"{label}: coverage against risk")
        ax.legend()
        ax = axes[1]
        eps = r["chance_constrained"].get("1.0")
        x, y, p = np.array(r["x"]), np.array(r["y"]), np.array(r["p"])
        cmap = plt.get_cmap("Reds")
        for cx, cy, pv in zip(x, y, p):
            vx, vy = hp.hexagon_vertices(cx, cy, 0.98, r["rotation"])
            ax.add_patch(Polygon(list(zip(vx, vy)), closed=True, facecolor=cmap(pv), edgecolor="#c0c0c0", linewidth=0.4))
        fence = r["fence"]
        ax.plot(fence["x"], fence["y"], "k-", linewidth=1.2)
        if eps:
            route = th[str(eps["tau"])]["route"]
            ax.plot(x[route], y[route], "-", color="#1d3557", linewidth=1.6)
            ax.set_title(f"No-go probability per hexagon; route with E <= 1\n(tau {eps['tau']}, {eps['hexagons']} hexagons, "
                         f"E = {eps['expected_entries']:.2f})")
        ax.set_aspect("equal")
        ax.set_xlim(0, hp.field_size)
        ax.set_ylim(0, hp.field_size)
        ax.set_xticks([])
        ax.set_yticks([])
        sm = plt.cm.ScalarMappable(cmap=cmap, norm=plt.Normalize(0, 1))
        plt.colorbar(sm, ax=ax, label="p (no-go probability)")
        save(fig, "07_uncertainty", f"{TAG[label]}_uncertainty.png", ["tradeoff", "probability_map"])


def case8():
    d = load_json("08_border_walk")
    if not d:
        return
    for label, r in d.items():
        mask, fx, fy = field(label)
        b, c = r["border_walk"], r["cases_1_2"]
        fig, axes = plt.subplots(1, 2, figsize=(15, 6.5))
        grid_map(axes[0], mask, fx, fy, b["shift_x"], b["shift_y"], b["rotation"],
                 f"Border walk: {b['hexagons']} hexagons, border strip {100 * b['border_coverage']:.1f}%\n"
                 f"twist {b['rotation']:.0f}, {r['evaluations']} placements tried")
        ax = axes[1]
        names = ["hexagons in one path", "area covered (%)", "border strip covered (%)"]
        a = [c["hexagons"], 100 * c["area_coverage"], 100 * c["border_coverage"]]
        bw = [b["hexagons"], 100 * b["area_coverage"], 100 * b["border_coverage"]]
        xs = np.arange(3)
        ax.bar(xs - 0.2, a, 0.4, color=GREY, label="cases 1-2 (grid, MC, GA)")
        ax.bar(xs + 0.2, bw, 0.4, color=C1, label="border walk")
        for i in range(3):
            ax.text(i - 0.2, a[i] + 1, f"{a[i]:.1f}", ha="center", fontsize=9)
            ax.text(i + 0.2, bw[i] + 1, f"{bw[i]:.1f}", ha="center", fontsize=9)
        ax.set_xticks(xs)
        ax.set_xticklabels(names)
        ax.set_title(f"{label}: border walk against the earlier searches")
        ax.legend()
        save(fig, "08_border_walk", f"{TAG[label]}_border_walk.png", ["grid", "comparison"])


def case9():
    d = load_json("09_two_fences")
    if not d:
        return
    sys.path.insert(0, os.path.join(CASES, "09_two_fences"))
    import two_fences as tf
    _, mask, _, shared_parts, sep_parts = tf.run()
    pr.BACKGROUND = TEST_BG
    fig, axes = plt.subplots(1, 2, figsize=(15, 7.5))
    for ax, key, parts, rots in ((axes[0], "shared", shared_parts, [d["shared"]["rotation"]] * 2),
                                 (axes[1], "separate", sep_parts, [d["separate"]["rotation_1"], d["separate"]["rotation_2"]])):
        ax.imshow(plt.imread(TEST_BG), extent=[0, 60, 0, 60], alpha=0.55)
        for (g, _), rot in zip(parts, rots):
            for x, y, ng in zip(g["all_x"], g["all_y"], g["all_nogo"]):
                vx, vy = hp.hexagon_vertices(x, y, 0.98, rot)
                ax.add_patch(Polygon(list(zip(vx, vy)), closed=True, facecolor="#8a8a8a" if ng else "none",
                                     edgecolor="#b0b0b0", linewidth=0.6))
        for fence in (d["fence_1"], d["fence_2"]):
            ax.plot(fence[0], fence[1], "k-", linewidth=1.5)
        for (cx, cy), rr in d["circles"]:
            ax.add_patch(plt.Circle((cx, cy), rr, fill=False, color="#f4a261", linewidth=1.5))
        t = d[key]["tour"]
        tx, ty = np.array(t["x"]), np.array(t["y"])
        o = t["order"] + t["order"][:1]
        ax.plot(tx[o], ty[o], "-", color="#7b2cbf", linewidth=1.4)
        ax.set_aspect("equal")
        ax.set_xlim(0, 60)
        ax.set_ylim(0, 60)
        ax.set_xticks([])
        ax.set_yticks([])
        r = d[key]
        ax.set_title(f"{'One shared grid' if key == 'shared' else 'A grid per fence'}: "
                     f"{r['fence_1']} + {r['fence_2']} = {r['total']} hexagons\none tour over both: {t['length']:.1f}")
    save(fig, "09_two_fences", "two_fences.png", ["shared_grid", "grid_per_fence"])


def case10():
    d = load_json("10_rl_placement")
    if not d:
        return
    for label, r in d.items():
        case = "01_test_field" if label == "Test field" else "02_real_field"
        s = load_json(case)["results"]["placement"]["searches"]
        fig, ax = plt.subplots(figsize=(8, 5.5))
        for k, col in (("grid", "#1d3557"), ("monte_carlo", "#f4a261"), ("genetic", "#9b5de5")):
            ax.plot(s[k]["history"], color=col, label=f"{k.replace('_', ' ')}: {s[k]['best_count']}")
        for i, run in enumerate(r["reinforce"]):
            ax.plot(run["history"], color=C1, alpha=0.5 + 0.2 * i, label=f"REINFORCE seed {i}: {run['best_count']}")
        ax.set_xlabel("placements tried")
        ax.set_ylabel("best hexagons in one path so far")
        ax.set_title(f"{label}: reinforcement learning against the earlier searches")
        ax.legend()
        save(fig, "10_rl_placement", f"{TAG[label]}_rl.png", ["convergence"])


if __name__ == "__main__":
    which = sys.argv[1:] or ["5", "6", "7", "8", "9", "10"]
    for w in which:
        globals()[f"case{w}"]()
        print("case", w, "charts done")
