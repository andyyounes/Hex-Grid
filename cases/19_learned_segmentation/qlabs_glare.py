"""
Case 19, part 2: train on a real QLabs photo too, and be more unsure under heavy glare.

1. QLabs photo. My QLabs overview screenshot of the real field (docs/images/qlabs_overview_real_field.png) is
   labelled from the scene itself, like the drawn photos. Its left half joins the training pixels; its right half
   is held out for testing. Compared: the model trained on drawn photos only, and the model with the QLabs half.

2. Glare. Plain temperature scaling uses one temperature everywhere, so under heavy glare the model stays as sure
   as in daylight, even where it is wrong (case 19: part of the real field's lake was called free with little
   doubt). Here the temperature grows with how washed out the photo is at that pixel:

       p = sigmoid( logit / (T * (1 + k * washed)) + c )

   T, k and c are fitted together on held-out photos with glare, by likelihood. Compared on unseen glare photos:
   calibration error inside the glare, and the share of no-go pixels wrongly called free that the model now flags
   as unsure (entropy at least 0.5 bits).

Run from the repository root:  python cases/19_learned_segmentation/qlabs_glare.py
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import learned_seg as ls  # noqa: E402

ROOT = ls.ROOT
QLABS = os.path.join(ROOT, "docs", "images", "qlabs_overview_real_field.png")


def ent(p):
    p = np.clip(p, 1e-6, 1 - 1e-6)
    return -(p * np.log2(p) + (1 - p) * np.log2(1 - p))


def balanced(F, lab, keep, n, rng):
    pos, neg = np.argwhere(keep & lab), np.argwhere(keep & ~lab)
    k = min(n // 2, len(pos), len(neg))
    out_x, out_y = [], []
    for pts, val in ((pos, 1), (neg, 0)):
        pick = pts[rng.choice(len(pts), k, replace=False)]
        out_x.append(F[pick[:, 0], pick[:, 1]])
        out_y.append(np.full(k, val, np.int8))
    return np.concatenate(out_x), np.concatenate(out_y)


def photo(field, seed, light, L):
    calib = ls.fs.calibration_points(field, 0.25)
    raw = L[light](ls.po.render_overview(field, 0.25, size_px=768, seed=seed), seed)
    clean, A = ls.clean_photo(raw, calib)
    lab, inside, xy = ls.truth(field, 0.25, A, raw.shape[:2])
    return raw, ls.features(clean, raw), lab, inside


def main():
    import cv2
    rng = np.random.default_rng(2)
    L = ls.lights()
    train_lights = ["day", "washed", "dusk 0.45", "dusk glare"]
    X, y = [], []
    for field, seeds in (("test_field", [11, 12, 13]), ("real_field", [11, 12])):
        for s in seeds:
            for nm in train_lights:
                raw, F, lab, inside = photo(field, s, nm, L)
                a, b = balanced(F, lab, inside, 20000, rng)
                X.append(a)
                y.append(b)
    X, y = np.concatenate(X), np.concatenate(y)

    # the QLabs screenshot: left half for training, right half held out
    q = cv2.imread(QLABS)[:, :, ::-1].copy()
    calib = ls.fs.calibration_points("real_field", 0.25)
    qc, qA = ls.clean_photo(q, calib)
    _, qin, (qX, qY) = ls.truth("real_field", 0.25, qA, q.shape[:2])
    qF = ls.features(qc, q)
    # QLabs draws its own tree and lake shapes, so pixel labels from the drawn scene don't fit. Label by hexagon
    # instead: near a no-go centre = no-go, far from every no-go centre and building = free, the ring between unused.
    edges, cells, r = ls.fs.field_geometry("real_field", 0.25)
    near = np.full(q.shape[:2], np.inf)
    for cx_, cy_, ng in cells:
        if ng:
            near = np.minimum(near, np.hypot(qX - cx_, qY - cy_))
    for bx, by, bl, bw, yaw in ls.fs.buildings("real_field", 0.25):
        near = np.minimum(near, np.hypot(qX - bx, qY - by) - max(bl, bw) / 2 + 0.45 * r)
    qlab = near < 0.45 * r
    sure = qlab | (near > 1.05 * r)
    half = np.zeros(q.shape[:2], bool)
    half[:, : q.shape[1] // 2] = True
    qx, qy = balanced(qF, qlab, qin & half & sure, 40000, rng)

    res = {}
    nets = {}
    for name, (Xt, yt) in (("drawn photos only", (X, y)),
                           ("with the QLabs half", (np.concatenate([X, qx]), np.concatenate([y, qy])))):
        net = ls.Net(X.shape[1])
        net.fit(Xt, yt)
        nets[name] = net
        test = qin & ~half
        p = net.prob(qF.reshape(-1, qF.shape[-1])).reshape(q.shape[:2])
        acc = float(((p > 0.5) == qlab)[test & sure].mean())
        found = missed = false_alarm = 0
        for cx_, cy_, ng in cells:                         # hexagons in the held-out half
            sel = test & (np.hypot(qX - cx_, qY - cy_) < 0.45 * r)
            if sel.sum() < 5:
                continue
            f_ = float((p[sel] > 0.5).mean())
            if ng:
                found += f_ >= 0.3
                missed += f_ < 0.3
            else:
                false_alarm += f_ >= 0.3
        res[name] = {"pixel_accuracy_right_half": round(acc, 3), "nogo_hexagons_found": int(found),
                     "nogo_hexagons_missed": int(missed), "free_hexagons_called_nogo": int(false_alarm)}
        print(name, res[name], flush=True)

    # glare-aware temperature, fitted on held-out glare photos, tested on others
    net = nets["with the QLabs half"]
    cal_x, cal_y, cal_w = [], [], []
    for field in ("test_field", "real_field"):
        raw, F, lab, inside = photo(field, 21, "dusk glare", L)
        idx = np.argwhere(inside)
        pick = idx[rng.choice(len(idx), 30000, replace=False)]
        cal_x.append(F[pick[:, 0], pick[:, 1]])
        cal_y.append(lab[pick[:, 0], pick[:, 1]])
        cal_w.append(F[pick[:, 0], pick[:, 1], 12])            # the "washed" feature
    cx, cy, cw = np.concatenate(cal_x), np.concatenate(cal_y), np.concatenate(cal_w)
    z = net.logit(cx)
    best, best0 = None, None
    for T in np.exp(np.linspace(np.log(0.3), np.log(5), 25)):
        for k in (0, 1, 2, 4, 8, 16, 32):
            for c in np.linspace(-4, 2, 25):
                pp = np.clip(1 / (1 + np.exp(-(z / (T * (1 + k * cw)) + c))), 1e-6, 1 - 1e-6)
                nll = -np.mean(cy * np.log(pp) + (1 - cy) * np.log(1 - pp))
                if best is None or nll < best[0]:
                    best = (nll, T, k, c)
                if k == 0 and (best0 is None or nll < best0[0]):
                    best0 = (nll, T, c)
    _, T, k, c = best
    _, T0, c0 = best0
    print(f"glare-aware calibration: T {T:.2f}, k {k}, shift {c:.2f} (plain: T {T0:.2f}, shift {c0:.2f})")

    rows = []
    for field in ("test_field", "real_field"):
        raw, F, lab, inside = photo(field, 31, "dusk glare", L)
        flat = F.reshape(-1, F.shape[-1])
        zz = net.logit(flat).reshape(raw.shape[:2])
        washed = F[..., 12]
        plain = 1 / (1 + np.exp(-(zz / T0 + c0)))
        aware = 1 / (1 + np.exp(-(zz / (T * (1 + k * washed)) + c)))
        glare = inside & (washed > 0.5)
        row = {"field": field, "glare_pixels": int(glare.sum())}
        for nm, p, rule in (("plain", plain, False), ("glare_aware", aware, False), ("glare_rule", plain, True)):
            unsure = ent(p) >= 0.5
            if rule:                                       # no light reaches the camera from under heavy glare
                unsure = unsure | (washed > 0.5)
            wrong_free = inside & lab & (p < 0.5)
            row[nm] = {"ece_in_glare": round(ls.ece(p[glare], lab[glare]), 3),
                       "ece_everywhere": round(ls.ece(p[inside], lab[inside]), 3),
                       "wrongly_free_pixels": int(wrong_free.sum()),
                       "wrongly_free_flagged_unsure": round(float(unsure[wrong_free].mean()) if wrong_free.any() else 1.0, 3),
                       "unsure_share": round(float(unsure[inside].mean()), 3)}
        rows.append(row)
        print(row, flush=True)
    res["glare"] = {"T": round(float(T), 3), "k": k, "shift": round(float(c), 3), "plain_T": round(float(T0), 3),
                    "plain_shift": round(float(c0), 3), "tests": rows}
    with open(os.path.join(HERE, "results_qlabs_glare.json"), "w") as f:
        json.dump(res, f, indent=1)


if __name__ == "__main__":
    main()
