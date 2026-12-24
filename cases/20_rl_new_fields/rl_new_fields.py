"""
Case 20: a reinforcement learning policy that reads the field, so it carries over to new fields.

Case 10's policy learns one placement for one field and has to start again on the next. Here the policy reads
the field first: it sees a coarse picture of the fence and the no-go zones and answers with a placement
(shift u, v and twist phi) straight away, with no search on the new field.

    features  phi(F): the field mask shrunk to 8 x 8 (share of no-go in each cell), the fence's main
              directions mod 60 degrees (sin and cos of 6 theta, weighted by edge length), and the free share
    policy    a ~ N(W phi(F) + b, sigma^2)  on (u, v, phi / 60), with sigma learned
    reward    hexagons in one connected path (as in cases 1-10), normalised per field: the advantage of a sample
              is its reward against the other samples on the same field, so big and small fields count alike

It is trained with REINFORCE (Williams 1992) on randomly made fields (a random fence and random no-go blobs)
and tested on fields it has never seen: new random fields, the test field and the real field. On each, it gets
one try (the mean placement) and ten tries (ten samples), against one and ten random placements and against the
250-placement search of cases 1-2.

Run from the repository root:  python cases/20_rl_new_fields/rl_new_fields.py
"""
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "cases", "10_rl_placement"))
import hex_path_planning as hp  # noqa: E402

TRAIN_FIELDS, SAMPLES, EPOCHS, LR = 300, 8, 6, 0.05


# --------------------------------------------------------------------------- fields

def random_field(rng, size=60):
    """A random fence (a lumpy polygon, sometimes long and thin, at a random angle) and 2-7 no-go blobs."""
    hp.field_size = size
    n = size * hp.pixels_per_unit
    k = rng.integers(5, 10)
    ang = np.sort(rng.uniform(0, 2 * math.pi, k))
    stretch, turn = rng.uniform(1.0, 1.8), rng.uniform(0, math.pi)
    rad = size * rng.uniform(0.3, 0.45, k)
    px, py = rad * np.cos(ang) * stretch, rad * np.sin(ang) / stretch
    fx = size / 2 + px * math.cos(turn) - py * math.sin(turn)
    fy = size / 2 + px * math.sin(turn) + py * math.cos(turn)
    fx, fy = np.clip(np.append(fx, fx[0]), 1, size - 1), np.clip(np.append(fy, fy[0]), 1, size - 1)
    ys, xs = np.mgrid[0:n, 0:n] / hp.pixels_per_unit
    X, Y = xs, size - ys
    inside = hp.points_in_polygon(X.ravel(), Y.ravel(), fx, fy).reshape(n, n)
    nogo = np.zeros((n, n), bool)
    for _ in range(rng.integers(2, 8)):
        cx, cy = rng.uniform(0.2, 0.8, 2) * size
        a, b, t = rng.uniform(2, 7), rng.uniform(1.5, 5), rng.uniform(0, math.pi)
        u, v = (X - cx) * math.cos(t) + (Y - cy) * math.sin(t), -(X - cx) * math.sin(t) + (Y - cy) * math.cos(t)
        nogo |= (u / a) ** 2 + (v / b) ** 2 < 1
    return {"mask": nogo | ~inside, "fx": fx, "fy": fy, "size": size}


def known_field(kind):
    import rl_placement as rl
    mask, fx, fy, searches = rl.load(kind)
    return {"mask": mask, "fx": np.asarray(fx), "fy": np.asarray(fy), "size": hp.field_size,
            "search_best": max(v["best_count"] for v in searches.values())}


def features(f):
    m = f["mask"].astype(float)
    n = m.shape[0]
    k = n // 8
    coarse = m[:k * 8, :k * 8].reshape(8, k, 8, k).mean((1, 3)).ravel()
    dx, dy = np.diff(f["fx"]), np.diff(f["fy"])
    L = np.hypot(dx, dy)
    th = np.arctan2(dy, dx)
    d6 = np.array([(L * np.sin(6 * th)).sum(), (L * np.cos(6 * th)).sum()]) / max(L.sum(), 1e-9)
    return np.concatenate([coarse, d6, [1 - m.mean()]])


def reward(f, a):
    hp.field_size = f["size"]
    u, v, t = np.asarray(a) % 1.0
    res = hp.evaluate_placement(f["mask"], f["fx"], f["fy"], float(u), float(v), float(t * 60))
    return res["count"]


# --------------------------------------------------------------------------- the policy

class Policy:
    def __init__(self, d, seed=0):
        rng = np.random.default_rng(seed)
        self.W = rng.normal(0, 0.01, (3, d))
        self.b = rng.random(3)
        self.log_sigma = np.log(np.full(3, 0.25))

    def mean(self, x):
        return self.W @ x + self.b

    def sample(self, x, rng, k):
        return self.mean(x) + np.exp(self.log_sigma) * rng.standard_normal((k, 3))

    def update(self, x, acts, rs, lr):
        mu, sig = self.mean(x), np.exp(self.log_sigma)
        adv = (rs - rs.mean()) / (rs.std() + 1e-9)
        z = (acts - mu) / sig
        g_mu = (adv[:, None] * z / sig).mean(0)          # d log pi / d mu
        self.W += lr * sig[:, None] ** 2 * np.outer(g_mu, x)
        self.b += lr * sig ** 2 * g_mu
        self.log_sigma = np.clip(self.log_sigma + lr * (adv[:, None] * (z ** 2 - 1)).mean(0), np.log(0.03), np.log(0.4))


def main():
    rng = np.random.default_rng(3)
    t0 = time.perf_counter()
    train = [random_field(rng) for _ in range(TRAIN_FIELDS)]
    Xtr = [features(f) for f in train]
    mu_x, sd_x = np.mean(Xtr, 0), np.std(Xtr, 0) + 1e-6
    norm = lambda x: (x - mu_x) / sd_x
    pol = Policy(len(Xtr[0]))
    curve = []
    for ep in range(EPOCHS):
        order = rng.permutation(len(train))
        gain = []
        for i in order:
            x = norm(Xtr[i])
            acts = pol.sample(x, rng, SAMPLES)
            rs = np.array([reward(train[i], a) for a in acts], float)
            gain.append(rs.mean())
            pol.update(x, acts, rs, LR)
        curve.append(float(np.mean(gain)))
        print(f"epoch {ep + 1}: mean hexagons per sample {curve[-1]:.1f}, sigma {np.exp(pol.log_sigma).round(3)}",
              flush=True)

    def test(f, label):
        x = norm(features(f))
        one = reward(f, pol.mean(x))
        ten = max(reward(f, a) for a in pol.sample(x, rng, 10))
        rand = [reward(f, rng.random(3)) for _ in range(10)]
        row = {"field": label, "policy_1": one, "policy_10": ten, "random_1": float(np.mean(rand)),
               "random_10": max(rand)}
        if "search_best" in f:
            row["search_250"] = f["search_best"]
        print(row, flush=True)
        return row

    rows = []
    trng = np.random.default_rng(99)
    new = [random_field(trng) for _ in range(20)]
    new_rows = [test(f, f"new field {i + 1}") for i, f in enumerate(new)]
    summary = {k: float(np.mean([r[k] for r in new_rows])) for k in ("policy_1", "policy_10", "random_1", "random_10")}
    summary["field"] = "20 new random fields (mean)"
    rows.append(summary)
    for kind, label in (("test", "test field"), ("real", "real field")):
        rows.append(test(known_field(kind), label))
    out = {"train_fields": TRAIN_FIELDS, "samples_per_field": SAMPLES, "epochs": EPOCHS, "curve": curve,
           "tests": rows, "new_fields": new_rows, "seconds": time.perf_counter() - t0}
    with open(os.path.join(HERE, "results.json"), "w") as fh:
        json.dump(out, fh, indent=1)
    draw(out)


def draw(out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rows = out["tests"]
    keys = [("random_1", "random, 1 try", "#bbbbbb"), ("policy_1", "policy, 1 try", "#2ba39a"),
            ("random_10", "random, best of 10", "#888888"), ("policy_10", "policy, best of 10", "#1d6f69"),
            ("search_250", "search, 250 tries", "#e0a030")]
    fig, ax = plt.subplots(figsize=(8, 4))
    w = 0.16
    for j, (k, lab, c) in enumerate(keys):
        xs = [i + (j - 2) * w for i, r in enumerate(rows) if k in r]
        ys = [r[k] for r in rows if k in r]
        ax.bar(xs, ys, w, label=lab, color=c)
    ax.set_xticks(range(len(rows)))
    ax.set_xticklabels([r["field"] for r in rows], fontsize=8)
    ax.set_ylabel("hexagons in one path")
    ax.set_title("A placement policy that reads the field, on fields it never saw", fontsize=10)
    ax.legend(fontsize=7, ncol=3)
    fig.tight_layout()
    os.makedirs(os.path.join(HERE, "charts"), exist_ok=True)
    fig.savefig(os.path.join(HERE, "charts", "new_fields.png"), dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    main()
