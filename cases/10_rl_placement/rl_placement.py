"""
Case 10: reinforcement learning for grid placement.

The placement is one action a = (u, v, phi): a shift inside one lattice period and a
twist in [0, 60) degrees. The reward is the number of hexagons in one path.
A Gaussian policy pi(a) = N(mu, diag(sigma^2)) over the normalised action is trained
with REINFORCE (Williams 1992) and a batch-mean baseline:

    grad J  ~  1/B sum_b (R_b - mean R) * grad log pi(a_b)
    grad_mu log pi = (a - mu) / sigma^2,   grad_{log sigma} log pi = (a - mu)^2 / sigma^2 - 1

With the same budget of 250 placements as grid search, Monte Carlo and the GA in cases 1-2,
this shows whether a learning policy finds as many hexagons. It is a single-field policy,
so it does not yet generalise to new fields; that would need a policy that reads the field.

Run from the repository root:  python cases/10_rl_placement/rl_placement.py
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
BUDGET, BATCH, LR = 250, 10, 0.08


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
        searches = json.load(f)["results"]["placement"]["searches"]
    return mask, fx, fy, searches


def reinforce(mask, fx, fy, seed):
    rng = np.random.default_rng(seed)
    mu = rng.random(3)
    log_sigma = np.log(np.full(3, 0.25))
    best, history = None, []

    def reward(a):
        u, v, t = a % 1.0
        rot = float(t * 60)
        sx, sy = hp.lattice_shift(float(u), float(v), rot)
        g = hp.build_waypoint_graph(mask, fx, fy, sx, sy, rot)
        return len(hp.largest_component(g["adj"])), (float(u), float(v), rot)

    for _ in range(BUDGET // BATCH):
        sigma = np.exp(log_sigma)
        acts = mu + sigma * rng.standard_normal((BATCH, 3))
        rs = []
        for a in acts:
            r, p = reward(a)
            rs.append(r)
            if best is None or r > best[0]:
                best = (r, p)
            history.append(best[0])
        rs = np.array(rs, float)
        adv = (rs - rs.mean()) / (rs.std() + 1e-9)
        z = (acts - mu) / sigma
        mu = (mu + LR * sigma * (adv[:, None] * z).mean(0)) % 1.0
        log_sigma = np.clip(log_sigma + LR * (adv[:, None] * (z ** 2 - 1)).mean(0), np.log(0.02), np.log(0.5))
    return best, history


def run():
    out = {}
    for label, kind in (("Test field", "test"), ("Real field", "real")):
        t0 = time.perf_counter()
        mask, fx, fy, searches = load(kind)
        runs = []
        for seed in range(3):
            best, hist = reinforce(mask, fx, fy, seed)
            runs.append({"best_count": best[0], "u": best[1][0], "v": best[1][1], "rotation": best[1][2],
                         "found_at": int(np.argmax(np.array(hist) >= best[0])) + 1, "history": hist})
        out[label] = {"reinforce": runs,
                      "others": {k: {"best_count": v["best_count"], "found_at": v["found_at"]} for k, v in searches.items()},
                      "seconds": time.perf_counter() - t0}
        print(f"\n===== {label} =====")
        for k, v in searches.items():
            print(f"  {k:12s}: {v['best_count']} hexagons (found after {v['found_at']})")
        for s, r in enumerate(runs):
            print(f"  REINFORCE seed {s}: {r['best_count']} hexagons (found after {r['found_at']})")
    with open(os.path.join(HERE, "results.json"), "w") as f:
        json.dump(out, f)
    return out


if __name__ == "__main__":
    run()
