"""
Case 19: a learned segmentation model, calibrated, that tells "partly no-go" apart from "unsure".

Cases 14 and 17 segment the overview photo with colour thresholds. Here a small neural network learns the no-go
probability of every pixel instead, from overview photos of both fields in many lights (day, washed out as in
QLabs, dusk, sun glare). Its probabilities are calibrated (temperature scaling, so that "70% no-go" is right
about 70% of the time). Then each hexagon gets two numbers instead of case 7's one:

    f_h = share of the hexagon's pixels that are no-go (p > 0.5)        how much of it is no-go
    u_h = mean binary entropy of p over the hexagon, in bits            how unsure the model is

A hexagon half covered by a tree has f = 0.5 and u low: the model is sure, it is just partly no-go. A hexagon
under sun glare has u high: the model can't tell. Case 7's single probability gives both a middle value.
The planner can then treat them differently: partly no-go is a geometry question (case 1-4's 30% rule), unsure
is a question for a second, closer photo.

The network: 14 features per pixel (the photo with the light undone as in case 14, its HSV, and 5 x 5 local
means and spreads), one hidden layer of 24, trained with Adam on balanced samples. Pure numpy.

Run from the repository root:
  python cases/19_learned_segmentation/learned_seg.py
Use it in case 14:
  python cases/14_onsite_planning/plan_onsite.py --segmenter model
"""
import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
for sub in ("", "cases/12_qdrone_sim", "cases/14_onsite_planning", "cases/17_scenarios"):
    sys.path.insert(0, os.path.join(ROOT, sub))
import field_scene as fs  # noqa: E402
import plan_onsite as po  # noqa: E402

MODEL = os.path.join(HERE, "model.npz")


# --------------------------------------------------------------------------- photos and labels

def lights():
    """(name, function on a uint8 RGB photo) for the lights the model is trained and tested in."""
    import scenarios as sc

    def washed(img, a=0.5, b=0.47):
        return np.clip(img.astype(float) * a + 255 * b, 0, 255).astype(np.uint8)

    def sky(img):
        return np.clip(img.astype(float) * 0.45 + 255 * (0.3 + 0.2 * np.array([0.75, 0.95, 1.0])), 0, 255).astype(np.uint8)

    def glare(img, light, seed):
        h, w = img.shape[:2]
        return sc.dusk(img, light=light, seed=seed, glare=(0.3 * w, 0.35 * h, 0.16 * w))

    return {"day": lambda im, s: im, "washed": lambda im, s: washed(im), "washed sky": lambda im, s: sky(im),
            "dusk 0.45": lambda im, s: sc.dusk(im, 0.45, seed=s), "dusk 0.3": lambda im, s: sc.dusk(im, 0.3, seed=s),
            "dusk glare": lambda im, s: glare(im, 0.45, s)}


def truth(field, scale, A, shape):
    """No-go label of every pixel from the scene itself: tree discs, lake discs and building roofs."""
    edges, cells, r = fs.field_geometry(field, scale)
    lake = fs.lake_cells(cells, r)
    inner = r * math.sqrt(3) / 2 * 0.95
    trng = np.random.default_rng(7)                        # the same tree sizes as render_overview
    sizes = [inner * trng.uniform(0.82, 1.0) for _ in cells]
    h, w = shape
    cols, rows = np.meshgrid(np.arange(w), np.arange(h))
    x, y = po.apply(A, cols.astype(float), rows.astype(float))
    lab = np.zeros(shape, bool)
    for (cx, cy, nogo), rad in zip(cells, sizes):
        if not nogo:
            continue
        rr = 1.05 * r if (cx, cy) in lake else rad
        lab |= (x - cx) ** 2 + (y - cy) ** 2 < rr ** 2
    for bx, by, bl, bw, yaw in fs.buildings(field, scale):
        c, s = math.cos(yaw), math.sin(yaw)
        u, v = c * (x - bx) + s * (y - by), -s * (x - bx) + c * (y - by)
        lab |= (np.abs(u) < (bl + 0.1) / 2) & (np.abs(v) < (bw + 0.1) / 2)
    a = max(abs(c_) for xy in fs.calibration_points(field, scale).values() for c_ in xy)
    inside = (np.abs(x) < a - 0.3) & (np.abs(y) < a - 0.3)  # inside the calibration square, off the squares
    return lab, inside, (x, y)


def clean_photo(img, calib):
    """The photo with the light undone (case 14), and its pixel-to-metre map."""
    import cv2
    found = po.locate_calibration(img, calib)
    if found is None:
        return None, None
    a_l, b_l = po.lighting_fit(found["blobs"])
    clean = (np.clip((img.astype(float) / 255.0 - b_l) / a_l, 0, 1) * 255).astype(np.uint8)
    if float(np.min(a_l)) < 0.5 and float(np.max(b_l)) < 0.3:
        clean = cv2.medianBlur(clean, 5)
    return clean, found["A"]


def features(clean, raw):
    """14 features per pixel: undone RGB, hue (as sin, cos), saturation, value, 5 x 5 means of R, G, B and S,
    the 5 x 5 spread of V, and how washed out the raw photo is there."""
    import cv2
    a = clean.astype(np.float32) / 255.0
    h, s, v = po.hsv(clean)
    hr = np.radians(h)
    m = lambda z: cv2.blur(z.astype(np.float32), (5, 5))
    sd = np.sqrt(np.maximum(m(v * v) - m(v) ** 2, 0))
    hw, sw, vw = po.hsv(raw)
    washed = m(((vw > 0.86) & (sw < 0.16)).astype(np.float32))
    F = np.stack([a[..., 0], a[..., 1], a[..., 2], np.sin(hr) * s, np.cos(hr) * s, s, v,
                  m(a[..., 0]), m(a[..., 1]), m(a[..., 2]), m(s), sd, washed, np.ones_like(v)], -1)
    return F.astype(np.float32)


# --------------------------------------------------------------------------- the network

class Net:
    def __init__(self, d, hidden=24, seed=0):
        rng = np.random.default_rng(seed)
        self.W1 = rng.normal(0, 1 / math.sqrt(d), (d, hidden)).astype(np.float32)
        self.b1 = np.zeros(hidden, np.float32)
        self.W2 = rng.normal(0, 1 / math.sqrt(hidden), (hidden, 1)).astype(np.float32)
        self.b2 = np.zeros(1, np.float32)
        self.T, self.c = 1.0, 0.0                           # temperature and shift (calibration)
        self.mu = self.sd = None

    def logit(self, X):
        Z = (X - self.mu) / self.sd
        H = np.maximum(Z @ self.W1 + self.b1, 0)
        return (H @ self.W2 + self.b2)[:, 0]

    def prob(self, X):
        return 1 / (1 + np.exp(-(self.logit(X) / self.T + self.c)))

    def fit(self, X, y, steps=3000, batch=4096, lr=3e-3, seed=0):
        rng = np.random.default_rng(seed)
        self.mu, self.sd = X.mean(0), X.std(0) + 1e-6
        self.mu[-1], self.sd[-1] = 0.0, 1.0
        params = [self.W1, self.b1, self.W2, self.b2]
        m = [np.zeros_like(p) for p in params]
        v = [np.zeros_like(p) for p in params]
        for t in range(1, steps + 1):
            idx = rng.integers(0, len(X), batch)
            Z = (X[idx] - self.mu) / self.sd
            yb = y[idx].astype(np.float32)
            A1 = Z @ self.W1 + self.b1
            H = np.maximum(A1, 0)
            out = (H @ self.W2 + self.b2)[:, 0]
            p = 1 / (1 + np.exp(-out))
            g = (p - yb)[:, None] / batch                    # d(BCE)/d(logit)
            gW2, gb2 = H.T @ g, g.sum(0)
            gH = g @ self.W2.T * (A1 > 0)
            gW1, gb1 = Z.T @ gH, gH.sum(0)
            for i, (pp, gg) in enumerate(zip(params, (gW1, gb1, gW2, gb2))):
                m[i] = 0.9 * m[i] + 0.1 * gg
                v[i] = 0.999 * v[i] + 0.001 * gg * gg
                pp -= lr * (m[i] / (1 - 0.9 ** t)) / (np.sqrt(v[i] / (1 - 0.999 ** t)) + 1e-8)

    def calibrate(self, X, y):
        """Temperature scaling with a bias (Platt): the T and shift that make the probabilities most likely on
        held-out pixels as they come. Training used balanced samples, so the shift moves the probabilities
        back to how common no-go really is."""
        z = self.logit(X)
        best = None
        for T in np.exp(np.linspace(np.log(0.3), np.log(5.0), 40)):
          for c in np.linspace(-4, 2, 31):
            p = np.clip(1 / (1 + np.exp(-(z / T + c))), 1e-6, 1 - 1e-6)
            nll = -np.mean(y * np.log(p) + (1 - y) * np.log(1 - p))
            if best is None or nll < best[0]:
                best = (nll, T, c)
        self.T, self.c = float(best[1]), float(best[2])
        return self.T

    def save(self, path):
        np.savez(path, W1=self.W1, b1=self.b1, W2=self.W2, b2=self.b2, T=self.T, c=self.c, mu=self.mu, sd=self.sd)

    @classmethod
    def load(cls, path):
        d = np.load(path)
        n = cls(d["W1"].shape[0], d["W1"].shape[1])
        n.W1, n.b1, n.W2, n.b2 = d["W1"], d["b1"], d["W2"], d["b2"]
        n.T, n.c, n.mu, n.sd = float(d["T"]), float(d["c"]), d["mu"], d["sd"]
        return n


def ece(p, y, bins=10):
    """Expected calibration error: how far the stated probability is from the observed share, on average."""
    e, edges = 0.0, np.linspace(0, 1, bins + 1)
    for lo, hi in zip(edges[:-1], edges[1:]):
        sel = (p >= lo) & (p < hi) if hi < 1 else (p >= lo)
        if sel.any():
            e += sel.mean() * abs(p[sel].mean() - y[sel].mean())
    return float(e)


# --------------------------------------------------------------------------- per hexagon

def hex_scores(field, scale, prob, xy, inside):
    """f (share of no-go pixels) and u (mean entropy in bits) for every hexagon of the scene's grid."""
    edges, cells, r = fs.field_geometry(field, scale)
    x, y = xy
    out = []
    for cx, cy, nogo in cells:
        sel = inside & ((x - cx) ** 2 + (y - cy) ** 2 < (0.9 * r) ** 2)
        if sel.sum() < 10:
            continue
        p = np.clip(prob[sel], 1e-6, 1 - 1e-6)
        ent = -(p * np.log2(p) + (1 - p) * np.log2(1 - p))
        out.append({"x": cx, "y": cy, "truth_nogo": bool(nogo), "f": float((p > 0.5).mean()), "u": float(ent.mean()),
                    "p_mean": float(p.mean())})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scale", type=float, default=0.25)
    ap.add_argument("--per-image", type=int, default=20000)
    a = ap.parse_args()
    import plan_onsite  # noqa: F401
    L = lights()
    train_lights = ["day", "washed", "dusk 0.45", "dusk glare"]
    test_lights = ["washed sky", "dusk 0.3", "dusk glare"]
    rng = np.random.default_rng(1)

    def sample(field, seeds, names, n, natural=False):
        Xs, ys = [], []
        calib = fs.calibration_points(field, a.scale)
        for s in seeds:
            base = po.render_overview(field, a.scale, size_px=768, seed=s)
            for nm in names:
                raw = L[nm](base, s)
                clean, A = clean_photo(raw, calib)
                if clean is None:
                    continue
                lab, inside, _ = truth(field, a.scale, A, raw.shape[:2])
                F = features(clean, raw)
                if natural:                                    # pixels as they come (for calibration)
                    pts = np.argwhere(inside)
                    pick = pts[rng.choice(len(pts), min(n, len(pts)), replace=False)]
                    Xs.append(F[pick[:, 0], pick[:, 1]])
                    ys.append(lab[pick[:, 0], pick[:, 1]].astype(np.int8))
                    continue
                pos, neg = np.argwhere(inside & lab), np.argwhere(inside & ~lab)
                k = min(n // 2, len(pos), len(neg))
                for pts, val in ((pos, 1), (neg, 0)):
                    pick = pts[rng.choice(len(pts), k, replace=False)]
                    Xs.append(F[pick[:, 0], pick[:, 1]])
                    ys.append(np.full(k, val, np.int8))
        return np.concatenate(Xs), np.concatenate(ys)

    print("making training photos ...", flush=True)
    Xtr, ytr = sample("test_field", [11, 12, 13], train_lights, a.per_image)
    X2, y2 = sample("real_field", [11, 12], train_lights, a.per_image)
    Xtr, ytr = np.concatenate([Xtr, X2]), np.concatenate([ytr, y2])
    Xcal, ycal = sample("test_field", [21], train_lights, a.per_image, natural=True)
    X3, y3 = sample("real_field", [21], train_lights, a.per_image, natural=True)
    Xcal, ycal = np.concatenate([Xcal, X3]), np.concatenate([ycal, y3])
    print(f"training on {len(Xtr)} pixels ...", flush=True)
    net = Net(Xtr.shape[1])
    net.fit(Xtr, ytr)
    p_raw = net.prob(Xcal)
    T = net.calibrate(Xcal, ycal)
    print(f"temperature {T:.2f}, shift {net.c:.2f}; calibration error {ece(p_raw, ycal):.3f} -> {ece(net.prob(Xcal), ycal):.3f}")
    net.save(MODEL)

    # test: unseen photos (seed 31), both fields, including lights not trained on; full images
    import cv2
    res = {"temperature": T, "shift": net.c, "ece_before": ece(p_raw, ycal), "ece_after": ece(net.prob(Xcal), ycal), "tests": []}
    out = os.path.join(HERE, "charts")
    os.makedirs(out, exist_ok=True)
    rel_p, rel_y = [], []
    for field in ("test_field", "real_field"):
        calib = fs.calibration_points(field, a.scale)
        base = po.render_overview(field, a.scale, size_px=768, seed=31)
        for nm in test_lights:
            raw = L[nm](base, 31)
            clean, A = clean_photo(raw, calib)
            if clean is None:
                continue
            lab, inside, xy = truth(field, a.scale, A, raw.shape[:2])
            F = features(clean, raw)
            prob = net.prob(F.reshape(-1, F.shape[-1])).reshape(raw.shape[:2])
            colour = po.color_masks(clean)["red"]
            iou = lambda m_: float(((m_ & lab) & inside).sum() / max(1, ((m_ | lab) & inside).sum()))
            hexes = hex_scores(field, a.scale, prob, xy, inside)
            row = {"field": field, "light": nm, "iou_model": round(iou(prob > 0.5), 3),
                   "iou_colour": round(iou(colour), 3),
                   "pixel_accuracy": round(float(((prob > 0.5) == lab)[inside].mean()), 4)}
            # partly against unsure: hexagons the model is sure about vs unsure about
            pf = [h_ for h_ in hexes if 0.15 < h_["f"] < 0.85 and h_["u"] < 0.3]
            un = [h_ for h_ in hexes if h_["u"] >= 0.3]
            row.update({"hexagons": len(hexes), "partly_nogo_sure": len(pf), "unsure": len(un)})
            res["tests"].append(row)
            print(f"{field} {nm:10s}: IoU model {row['iou_model']}, colour thresholds {row['iou_colour']}; "
                  f"{len(pf)} hexagons partly no-go (sure), {len(un)} unsure", flush=True)
            sel = inside.ravel()
            take = rng.choice(np.nonzero(sel)[0], 20000, replace=False)
            rel_p.append(prob.ravel()[take])
            rel_y.append(lab.ravel()[take])
            if nm in ("dusk glare", "washed sky"):
                draw_maps(field, nm, raw, prob, hexes, a.scale, out)
    rp, ry = np.concatenate(rel_p), np.concatenate(rel_y)
    res["ece_unseen_photos"] = ece(rp, ry)
    print(f"calibration error on the unseen photos: {res['ece_unseen_photos']:.3f}")
    draw_reliability(rp, ry, out)
    with open(os.path.join(HERE, "results.json"), "w") as f:
        json.dump(res, f, indent=1)


def draw_maps(field, light, raw, prob, hexes, scale, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import RegularPolygon
    _, _, r = fs.field_geometry(field, scale)
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.6))
    axes[0].imshow(raw)
    axes[0].set_title(f"overview photo ({light})", fontsize=9)
    for ax, key, cmap, title in ((axes[1], "f", "Reds", "f: share of the hexagon that is no-go"),
                                 (axes[2], "u", "Purples", "u: how unsure the model is (bits)")):
        for h_ in hexes:
            ax.add_patch(RegularPolygon((h_["x"], h_["y"]), 6, radius=r * 0.97, orientation=math.pi / 6,
                                        facecolor=plt.get_cmap(cmap)(min(1.0, h_[key])), edgecolor="#cccccc", lw=0.3))
        ax.set_aspect("equal")
        ax.autoscale_view()
        ax.set_title(title, fontsize=9)
    for ax in axes:
        ax.set_xticks([])
        ax.set_yticks([])
    fig.tight_layout()
    fig.savefig(os.path.join(out, f"{field}_{light.replace(' ', '_')}_partly_vs_unsure.png"), dpi=120)
    plt.close(fig)


def draw_reliability(p, y, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    bins = np.linspace(0, 1, 11)
    mid, frac, cnt = [], [], []
    for lo, hi in zip(bins[:-1], bins[1:]):
        sel = (p >= lo) & (p < hi)
        if sel.sum() > 50:
            mid.append(p[sel].mean())
            frac.append(y[sel].mean())
            cnt.append(sel.sum())
    fig, ax = plt.subplots(figsize=(4.6, 4.2))
    ax.plot([0, 1], [0, 1], "--", color="#999999", label="perfectly calibrated")
    ax.plot(mid, frac, "o-", color="#2ba39a", label="model, on unseen photos")
    ax.set_xlabel("predicted no-go probability")
    ax.set_ylabel("share that really is no-go")
    ax.set_title(f"Calibration (ECE {ece(p, y):.3f})", fontsize=10)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "reliability.png"), dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    main()
