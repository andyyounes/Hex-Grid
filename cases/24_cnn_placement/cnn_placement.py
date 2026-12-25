"""
Case 24: a convolutional network that sees the field at hexagon scale and picks the grid placement.

Case 20's policy saw the field as an 8 x 8 picture and didn't beat a random placement. Here a small
convolutional network sees the whole mask at 64 x 64 (a hexagon of radius 2 units is about 4 pixels wide), and
answers with a score for each of 216 placements (6 x 6 shifts in one lattice period, 6 twists from 0 to 50
degrees). On a new field it is tried as:
  1 try     fly the placement it scores highest
  10 tries  evaluate its 10 highest-scored placements and keep the best
against 1 and 10 random placements, and against all 216 (the best the grid of placements can do).

Training is supervised, since every placement of a training field can be scored exactly: the target is the
softmax of each field's placement scores (hexagons in one path, scaled so the best is 1), and the loss is the
cross-entropy with the network's softmax. 300 random fields for training, 30 new random fields and the two
real ones for testing. Pure numpy: two convolution layers (8 and 16 filters), max pooling and a dense layer,
trained with Adam.

Run from the repository root:  python cases/24_cnn_placement/cnn_placement.py
"""
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "cases", "20_rl_new_fields"))
sys.path.insert(0, os.path.join(ROOT, "cases", "10_rl_placement"))
import rl_new_fields as rf  # noqa: E402

S, T = 6, 6                       # shifts per axis, twists
GRID = [(u / S, v / S, t / T) for t in range(T) for u in range(S) for v in range(S)]
N_TRAIN, N_TEST, IMG = 300, 30, 64
DATA = os.path.join(HERE, "data.npz")


def image(f):
    m = f["mask"].astype(np.float32)
    n = m.shape[0]
    k = n // IMG
    return m[:k * IMG, :k * IMG].reshape(IMG, k, IMG, k).mean((1, 3))


def scores(f):
    return np.array([rf.reward(f, a) for a in GRID], np.float32)


def make_data():
    rng = np.random.default_rng(5)
    X, Y = [], []
    t0 = time.perf_counter()
    for i in range(N_TRAIN + N_TEST):
        f = rf.random_field(rng)
        X.append(image(f))
        Y.append(scores(f))
        if (i + 1) % 30 == 0:
            print(f"{i + 1} fields scored ({time.perf_counter() - t0:.0f} s)", flush=True)
    np.savez(DATA, X=np.array(X), Y=np.array(Y))


# --------------------------------------------------------------------------- a small CNN in numpy

def im2col(x, k):
    """x: (N, C, H, W) -> (N, H', W', C*k*k) for a valid k x k convolution."""
    N, C, H, W = x.shape
    s = np.lib.stride_tricks.sliding_window_view(x, (k, k), axis=(2, 3))     # N, C, H', W', k, k
    return s.transpose(0, 2, 3, 1, 4, 5).reshape(N, H - k + 1, W - k + 1, C * k * k)


def col2im(dcol, shape, k):
    N, C, H, W = shape
    Ho, Wo = H - k + 1, W - k + 1
    d = dcol.reshape(N, Ho, Wo, C, k, k)
    dx = np.zeros(shape, np.float32)
    for i in range(k):
        for j in range(k):
            dx[:, :, i:i + Ho, j:j + Wo] += d[:, :, :, :, i, j].transpose(0, 3, 1, 2)
    return dx


def pool(x, p):
    N, C, H, W = x.shape
    x = x[:, :, :H // p * p, :W // p * p].reshape(N, C, H // p, p, W // p, p)
    out = x.max((3, 5))
    mask = x == out[:, :, :, None, :, None]
    return out, mask


def unpool(d, mask, shape, p):
    N, C, H, W = shape
    g = (mask * d[:, :, :, None, :, None]).reshape(N, C, H // p * p, W // p * p)
    out = np.zeros(shape, np.float32)
    out[:, :, :H // p * p, :W // p * p] = g
    return out


class CNN:
    def __init__(self, seed=0):
        r = np.random.default_rng(seed)
        self.p = {"W1": r.normal(0, 0.2, (25, 8)).astype(np.float32), "b1": np.zeros(8, np.float32),
                  "W2": r.normal(0, 0.12, (72, 16)).astype(np.float32), "b2": np.zeros(16, np.float32)}
        d = 16 * 7 * 7
        self.p["W3"] = r.normal(0, 1 / np.sqrt(d), (d, len(GRID))).astype(np.float32)
        self.p["b3"] = np.zeros(len(GRID), np.float32)
        self.m = {k: np.zeros_like(v) for k, v in self.p.items()}
        self.v = {k: np.zeros_like(v) for k, v in self.p.items()}
        self.t = 0

    def forward(self, x):
        c = {}
        x = x[:, None]                                                   # N,1,64,64
        c["x"] = x
        c1 = im2col(x, 5)                                               # N,60,60,25
        a1 = c1 @ self.p["W1"] + self.p["b1"]                          # N,60,60,8
        c["c1"], c["a1"] = c1, a1
        h1 = np.maximum(a1, 0).transpose(0, 3, 1, 2)                   # N,8,60,60
        p1, m1 = pool(h1, 4)                                            # N,8,15,15
        c["h1s"], c["m1"] = h1.shape, m1
        c2 = im2col(p1, 3)                                              # N,13,13,72
        a2 = c2 @ self.p["W2"] + self.p["b2"]                          # N,13,13,16
        c["p1s"], c["c2"], c["a2"] = p1.shape, c2, a2
        h2 = np.maximum(a2, 0).transpose(0, 3, 1, 2)                   # N,16,13,13
        p2, m2 = pool(h2, 2)                                            # N,16,6,6 -> pad to 7
        p2 = np.pad(p2, ((0, 0), (0, 0), (0, 1), (0, 1)))
        c["h2s"], c["m2"] = h2.shape, m2
        z = p2.reshape(len(x), -1)
        c["z"] = z
        return z @ self.p["W3"] + self.p["b3"], c

    def step(self, x, target, lr=2e-3):
        out, c = self.forward(x)
        q = np.exp(out - out.max(1, keepdims=True))
        q /= q.sum(1, keepdims=True)
        loss = -np.mean(np.sum(target * np.log(q + 1e-9), 1))
        g = (q - target) / len(x)
        grads = {"W3": c["z"].T @ g, "b3": g.sum(0)}
        dz = (g @ self.p["W3"].T).reshape(len(x), 16, 7, 7)[:, :, :6, :6]
        dh2 = unpool(dz, c["m2"], c["h2s"], 2)
        da2 = dh2.transpose(0, 2, 3, 1) * (c["a2"] > 0)
        grads["W2"] = c["c2"].reshape(-1, 72).T @ da2.reshape(-1, 16)
        grads["b2"] = da2.sum((0, 1, 2))
        dc2 = da2 @ self.p["W2"].T
        dp1 = col2im(dc2, c["p1s"], 3)
        dh1 = unpool(dp1, c["m1"], c["h1s"], 4)
        da1 = dh1.transpose(0, 2, 3, 1) * (c["a1"] > 0)
        grads["W1"] = c["c1"].reshape(-1, 25).T @ da1.reshape(-1, 8)
        grads["b1"] = da1.sum((0, 1, 2))
        self.t += 1
        for k in self.p:
            self.m[k] = 0.9 * self.m[k] + 0.1 * grads[k]
            self.v[k] = 0.999 * self.v[k] + 0.001 * grads[k] ** 2
            mh, vh = self.m[k] / (1 - 0.9 ** self.t), self.v[k] / (1 - 0.999 ** self.t)
            self.p[k] -= lr * mh / (np.sqrt(vh) + 1e-8)
        return float(loss)


def targets(Y, temp=0.01):
    """Softmax of placement scores scaled so each field's best is 1; temp 0.01 = a 1% better placement counts e times more."""
    z = Y / Y.max(1, keepdims=True)
    z = (z - z.max(1, keepdims=True)) / temp
    e = np.exp(z)
    return (e / e.sum(1, keepdims=True)).astype(np.float32)


def main():
    if not os.path.exists(DATA):
        make_data()
    d = np.load(DATA)
    X, Y = d["X"], d["Y"]
    Xtr, Ytr, Xte, Yte = X[:N_TRAIN], Y[:N_TRAIN], X[N_TRAIN:], Y[N_TRAIN:]
    Ptr = targets(Ytr)
    net = CNN()
    rng = np.random.default_rng(0)
    curve = []
    for ep in range(40):
        order = rng.permutation(N_TRAIN)
        losses = [net.step(Xtr[order[i:i + 16]], Ptr[order[i:i + 16]]) for i in range(0, N_TRAIN, 16)]
        curve.append(float(np.mean(losses)))
        if (ep + 1) % 5 == 0:
            print(f"epoch {ep + 1}: loss {curve[-1]:.3f}", flush=True)

    def evaluate(x, y, label):
        out, _ = net.forward(x[None])
        rank = np.argsort(-out[0])
        rr = np.random.default_rng(1)
        rand = [y[rr.integers(len(GRID))] for _ in range(1000)]
        rand10 = [y[rr.choice(len(GRID), 10, replace=False)].max() for _ in range(1000)]
        return {"field": label, "cnn_1": float(y[rank[0]]), "cnn_10": float(y[rank[:10]].max()),
                "random_1": float(np.mean(rand)), "random_10": float(np.mean(rand10)),
                "best_of_216": float(y.max()), "worst_of_216": float(y.min())}

    rows = [evaluate(Xte[i], Yte[i], f"new field {i + 1}") for i in range(N_TEST)]
    mean = {k: float(np.mean([r[k] for r in rows])) for k in rows[0] if k != "field"}
    share = lambda k: float(np.mean([(r[k] - r["worst_of_216"]) / max(1e-9, r["best_of_216"] - r["worst_of_216"])
                                     for r in rows]))
    mean["field"] = f"{N_TEST} new random fields (mean)"
    mean["gap_closed"] = {k: round(share(k), 3) for k in ("cnn_1", "cnn_10", "random_1", "random_10")}
    tests = [mean]
    for kind, label in (("test", "test field"), ("real", "real field")):
        f = rf.known_field(kind)
        tests.append(evaluate(image(f), scores(f), label))
    for r in tests:
        print(r, flush=True)
    with open(os.path.join(HERE, "results.json"), "w") as fh:
        json.dump({"curve": curve, "tests": tests, "new_fields": rows}, fh, indent=1)
    draw(tests)


def draw(tests):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    keys = [("random_1", "random, 1 try", "#bbbbbb"), ("cnn_1", "CNN, 1 try", "#2ba39a"),
            ("random_10", "random, best of 10", "#888888"), ("cnn_10", "CNN, best of its top 10", "#1d6f69"),
            ("best_of_216", "best of all 216", "#e0a030")]
    fig, axes = plt.subplots(1, len(tests), figsize=(11, 3.8))
    for ax, r in zip(axes, tests):
        vals = [r[k] for k, _, _ in keys]
        ax.bar(range(len(keys)), vals, color=[c for _, _, c in keys])
        lo = min(vals)
        ax.set_ylim(lo - 0.06 * lo, max(vals) + 0.02 * lo)
        ax.set_xticks([])
        ax.set_title(r["field"], fontsize=9)
    axes[0].set_ylabel("hexagons in one path")
    fig.legend([plt.Rectangle((0, 0), 1, 1, color=c) for _, _, c in keys], [l for _, l, _ in keys],
               loc="lower center", ncol=5, fontsize=8)
    fig.suptitle("A convolutional network picks the grid placement on fields it never saw", fontsize=10)
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    os.makedirs(os.path.join(HERE, "charts"), exist_ok=True)
    fig.savefig(os.path.join(HERE, "charts", "cnn_placement.png"), dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    main()
