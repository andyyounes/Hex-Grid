"""
Case 14: plan on site. Before the mission, one photo of the whole field is taken from high above.
Everything the drone then flies comes from that photo, not from a prepared file:

  1. photo     the QDrone 2 climbs above the middle of the field until its downward camera sees the
               whole fence and the three calibration squares, and takes one overview image
               (a camera above the field is the fallback)
  2. metres    three coloured squares at known places (cyan +x, magenta +y, yellow -x -y) turn
               pixels into metres with an affine map  [x y]^T = A [u v 1]^T  fitted to the three pairs
  3. segment   trees (green canopy) or red blocks = no-go, brown wooden fence = boundary (the walls are closed, the inside is filled, and its
               outline becomes the fence polygon)
  4. plan      the planner of cases 1-4: best grid placement (grid search, Monte Carlo, GA), coverage
               tour around no-go zones, energy 2-opt (length + 2 x turning), battery flights with a
               20% reserve
  5. fly       the case 12 PID controller flies the flights (QDrone 2 in QLabs, or a stand-in)

The scene in QLabs is built from a field's results.json, so the photo can be checked against the truth:
how many no-go blocks were found, and how well the fence matches.

Backends:
  --backend simulate     the overview photo is drawn here (with noise and blur), the stand-in drone flies
  --backend qlabs        QLabs builds the field, a free camera takes the photo, the QDrone 2 flies
  --backend qlabs-shape  as qlabs, but the drone is drawn with basic shapes (qvl without QDrone 2)

Run from the repository root:
  python cases/14_onsite_planning/plan_onsite.py
  python cases/14_onsite_planning/plan_onsite.py --backend qlabs --field test_field --flights 1
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "cases", "12_qdrone_sim"))
import field_scene as fs  # noqa: E402
import hex_path_planning as hp  # noqa: E402
import qdrone_missions as qm  # noqa: E402

COLORS_RGB = {"red": (220, 45, 45), "blue": (26, 64, 217), "cyan": (13, 204, 217), "magenta": (217, 26, 204),
              "wood": (107, 66, 28), "tree": (40, 110, 38), "barn": (158, 31, 26), "pond": (51, 115, 191),
              "yellow": (242, 217, 13), "ground": (196, 199, 204), "pad": (28, 28, 32)}


# --------------------------------------------------------------------------- 1. photo

def render_overview(field, scale, size_px=1024, view_half=None, seed=0, nogo_style="trees"):
    """A stand-in for the camera above the field: the QLabs scene drawn from straight above, with
    shadows, sensor noise and blur, and the image rotated by an unknown angle. RGB uint8."""
    from PIL import Image, ImageDraw, ImageFilter
    edges, cells, r = fs.field_geometry(field, scale)
    half = max(max(abs(c) for e in edges for p in e for c in p), 2.0)
    view_half = view_half or 1.45 * (half + 1.0)
    rng = np.random.default_rng(seed)
    yaw = rng.uniform(-25, 25)                               # camera not lined up with the field
    big = size_px * 2

    def px(x, y):
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        xr, yr = c * x - s * y, s * x + c * y
        return ((xr + view_half) / (2 * view_half) * big, (view_half - yr) / (2 * view_half) * big)

    m_per_px = 2 * view_half / big
    img = Image.new("RGB", (big, big), COLORS_RGB["ground"])
    d = ImageDraw.Draw(img)
    for gx in np.arange(-view_half, view_half, 1.0):         # floor grid, like the QLabs plane
        d.line([px(gx, -view_half * 2), px(gx, view_half * 2)], fill=(170, 172, 178), width=2)
        d.line([px(-view_half * 2, gx), px(view_half * 2, gx)], fill=(170, 172, 178), width=2)
    inner = r * math.sqrt(3) / 2 * 0.95
    ga = half + 2.5                                          # pale grass meadow
    d.polygon([px(sx * ga, sy * ga) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))], fill=(148, 173, 115))
    xs = [c for e in edges for q in e for c in q[:1]]       # gravel track across the field
    ys = [c for e in edges for q in e for c in q[1:]]
    cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
    span = max(max(xs) - min(xs), max(ys) - min(ys))
    ca, sa = math.cos(0.45), math.sin(0.45)
    tcx, tcy = cx, cy - 0.15 * span
    d.polygon([px(tcx + ca * u_ - sa * v_, tcy + sa * u_ + ca * v_) for u_, v_ in
               ((-0.575 * span, -0.175), (0.575 * span, -0.175), (0.575 * span, 0.175), (-0.575 * span, 0.175))],
              fill=(158, 158, 153))
    lake = fs.lake_cells(cells, r) if nogo_style != "blocks" else set()
    for x, y, nogo in cells:                                 # lakes first, under everything else
        if (x, y) in lake:
            u, v = px(x, y)
            rr = 1.05 * r / m_per_px
            d.ellipse([u - rr, v - rr, u + rr, v + rr], fill=(41, 107, 199))
    trng = np.random.default_rng(7)
    sizes = [inner * trng.uniform(0.82, 1.0) for _ in cells]
    for (x, y, nogo), rad in zip(cells, sizes):              # shadows first, then the trees
        if nogo and (x, y) not in lake:
            u, v = px(x + 0.15, y - 0.15)
            rr = rad / m_per_px
            d.ellipse([u - rr, v - rr, u + rr, v + rr], fill=(120, 122, 128))
    greens = [(33, 107, 33), (51, 133, 41), (23, 89, 31), (61, 120, 26)]
    for k, ((x, y, nogo), rad) in enumerate(zip(cells, sizes)):
        if nogo and (x, y) not in lake:
            g = greens[k % len(greens)]
            if nogo_style == "blocks":
                g = COLORS_RGB["red"]
            u, v = px(x, y)
            rr = rad / m_per_px
            d.ellipse([u - rr, v - rr, u + rr, v + rr], fill=g)
            if nogo_style != "blocks":                       # lighter top of the canopy
                q = rr * 0.45
                d.ellipse([u - q - rr * 0.2, v - q - rr * 0.2, u + q - rr * 0.2, v + q - rr * 0.2],
                          fill=tuple(min(255, c + 30) for c in g))
    a = half + 1.0                                           # what lies outside the field
    d.ellipse([*(min(c) for c in zip(px(-a - 3.1, a * 0.3 - 0.75), px(-a - 0.9, a * 0.3 + 0.75))),
               *(max(c) for c in zip(px(-a - 3.1, a * 0.3 - 0.75), px(-a - 0.9, a * 0.3 + 0.75)))],
              fill=COLORS_RGB["pond"])
    bx, by = a + 2.2, a * 0.4
    d.polygon([px(bx + sx * 0.75, by + sy * 0.55) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))],
              fill=COLORS_RGB["barn"])
    for k in range(14):
        ang = 2 * math.pi * k / 14 + 0.4
        tx, ty = (a + 2.0) * math.cos(ang), (a + 2.0) * math.sin(ang)
        u, v = px(tx, ty)
        rr = 0.4 / m_per_px
        d.ellipse([u - rr, v - rr, u + rr, v + rr], fill=COLORS_RGB["tree"])
    for bx_, by_, bl, bw, byaw in fs.buildings(field, scale):  # red roofs of the buildings
        c_, s_ = math.cos(byaw), math.sin(byaw)
        hl, hw = (bl + 0.1) / 2, (bw + 0.1) / 2
        u, v = px(bx_ + 0.12, by_ - 0.12)
        d.polygon([px(bx_ + 0.12 + c_ * a_ - s_ * b_, by_ - 0.12 + s_ * a_ + c_ * b_) for a_, b_ in
                   ((-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw))], fill=(110, 118, 95))
        d.polygon([px(bx_ + c_ * a_ - s_ * b_, by_ + s_ * a_ + c_ * b_) for a_, b_ in
                   ((-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw))], fill=(184, 33, 26))
    for (x0, y0), (x1, y1) in edges:                         # wooden fence: top rail and posts
        d.line([px(x0, y0), px(x1, y1)], fill=COLORS_RGB["wood"], width=max(3, int(0.1 / m_per_px)))
    for name, (x, y) in fs.calibration_points(field, scale).items():
        corners = [px(x + sx * 0.25, y + sy * 0.25) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        d.polygon(corners, fill=COLORS_RGB[name])
    img = img.filter(ImageFilter.GaussianBlur(1.2)).resize((size_px, size_px), Image.BILINEAR)
    a = np.asarray(img).astype(float) + rng.normal(0, 6, (size_px, size_px, 3))
    return np.clip(a, 0, 255).astype(np.uint8)


def qlabs_overview(qlabs, field, scale, size_px=640, fov=60.0):
    """Builds the field in QLabs, then takes one photo with a free camera straight above it."""
    from qvl.free_camera import QLabsFreeCamera
    import cv2
    edges, _, _ = fs.field_geometry(field, scale)
    half = max(max(abs(c) for e in edges for p in e for c in p), 2.0)
    height = 1.35 * (half + 1.5) / math.tan(math.radians(fov / 2))
    cam = QLabsFreeCamera(qlabs)
    cam.spawn_degrees(location=[0, 0, height], rotation=[0, 90, 0])
    cam.set_camera_properties(fieldOfView=fov, depthOfField=False, aperture=2.3, focusDistance=10.0)
    cam.set_image_capture_resolution(width=size_px, height=size_px)
    cam.possess()
    time.sleep(1.5)                                          # let the scene finish rendering
    import threading
    box = {}
    worker = threading.Thread(target=lambda: box.update(out=cam.get_image()), daemon=True)
    worker.start()
    worker.join(20.0)                                        # never wait for ever on the camera
    ok, img = box.get("out", (False, None))
    if not ok or img is None:
        raise SystemExit("The overview camera sent no image within 20 s. Try --survey drone.")
    return cv2.cvtColor(img, cv2.COLOR_BGR2RGB), height


TRACE = []          # the whole trajectory: [t, x, y, z, phase], phases: survey, planning, to base, flight N


_T0 = []
LIVE_MAP = []       # the live map window, once there is a plan to draw
PLAN_VIEW = []      # the planning window, while the plan is being made


def record(p, phase, dt=0.05, realtime=False):
    """Adds one point to the trajectory: wall-clock time in QLabs, simulated time otherwise."""
    if realtime:
        if not _T0:
            _T0.append(time.time() - (TRACE[-1][0] if TRACE else 0.0))
        t = time.time() - _T0[0]
    else:
        t = TRACE[-1][0] + dt if TRACE else 0.0
    TRACE.append([round(t, 2), round(float(p[0]), 3), round(float(p[1]), 3), round(float(p[2]), 3), phase])
    if LIVE_MAP:
        LIVE_MAP[0].update([p], [phase], t)


def goto(drone, target, v_max=1.5, tol=0.15, timeout=90.0, dt=0.05, state=None, phase="survey"):
    """Flies the drone to a point with the case 12 PID controller. Returns (position, yaw, velocity)."""
    ctrl = qm.PID()
    p, yaw, v, _ = state if state else drone.step([0, 0, 0], dt)
    t = 0.0
    while t < timeout:
        tick = time.time()
        err = np.array(target, float) - p
        if np.linalg.norm(err) < tol and np.linalg.norm(v) < 0.15:
            break
        p, yaw, v, _ = drone.step(qm.to_body(ctrl(err, v, dt, v_max), yaw), dt)
        record(p, phase, dt, drone.realtime)
        t += dt
        if hasattr(drone, "show_live"):
            drone.show_live()
        if drone.realtime:
            time.sleep(max(0.0, dt - (time.time() - tick)))
    return p, yaw, v, False


def hold_while(drone, target, busy, state, dt=0.05, phase="planning"):
    """Keeps the drone hovering at target (PID) for as long as busy() is True, e.g. while it plans."""
    ctrl = qm.PID()
    p, yaw, v, _ = state
    while busy():
        tick = time.time()
        p, yaw, v, _ = drone.step(qm.to_body(ctrl(np.array(target, float) - p, v, dt, 0.5), yaw), dt)
        record(p, phase, dt, drone.realtime)
        if hasattr(drone, "show_live"):
            drone.show_live()
        if PLAN_VIEW:
            PLAN_VIEW[0].show()
        if drone.realtime:
            time.sleep(max(0.0, dt - (time.time() - tick)))
    return p, yaw, v, False


def field_box_px(A, calib):
    """Pixel corners of the square that the three calibration squares mark out around the field."""
    a = max(abs(c) for xy in calib.values() for c in xy)
    corners = np.array([[-a, -a], [a, -a], [a, a], [-a, a]], float)
    u, v = apply(inverse(A), corners[:, 0], corners[:, 1])
    return np.stack([u, v], axis=1)


def sees_whole_field(rgb, calib, margin_px=3):
    """True when all three calibration squares show and the square they mark out around the field lies
    inside the photo. Anything outside that square (the drone's own legs, the plane's edge) is ignored."""
    found = locate_calibration(rgb, calib)
    if found is None:
        return False
    box = field_box_px(found["A"], calib)
    h, w = rgb.shape[:2]
    framed = bool((box[:, 0] >= margin_px).all() and (box[:, 0] < w - margin_px).all()
                  and (box[:, 1] >= margin_px).all() and (box[:, 1] < h - margin_px).all())
    if not framed:
        return False
    try:                                                     # the fence has to show too, closed, inside the square
        import cv2
        masks, A = photo_masks(rgb, calib)
        poly, inside = fence_from_walls(masks["blue"])
        box_area = abs(cv2.contourArea(box.astype(np.float32)))
        return bool(inside.sum() > 0.25 * box_area)
    except Exception:
        return False


def drone_overview(drone, field, scale, start_alt=6.0, step=2.0, max_alt=40.0, save_dir=None):
    """The QDrone 2 takes the overview photo itself: it climbs above the middle of the field, a few metres
    at a time, until its downward camera sees the whole fence and all three calibration squares."""
    import cv2
    calib = fs.calibration_points(field, scale)
    state = None
    alt = start_alt
    while alt <= max_alt:
        drone.overlay = f"survey: climbing to {alt:.0f} m"
        print(f"climbing to {alt:.0f} m ...", flush=True)
        state = goto(drone, [0.0, 0.0, alt], state=state)
        print(f"  at {state[0][2]:.1f} m, taking a test photo", flush=True)
        state = hold_while(drone, state[0].copy(), lambda t0=time.time(): time.time() - t0 < 1.0, state,
                           phase="survey") \
            if drone.realtime else state                     # let the drone settle and the image update
        ok, _, img = drone.drone.get_image(drone.drone.CAMERA_DOWNWARD)
        if ok and img is not None and img.size:
            if save_dir:
                os.makedirs(save_dir, exist_ok=True)
                cv2.imwrite(os.path.join(save_dir, f"test_photo_{alt:02.0f}m.jpg"), img)
            rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            if sees_whole_field(rgb, calib):
                print(f"the drone sees the whole field from {alt:.0f} m ({rgb.shape[1]}x{rgb.shape[0]} photo)")
                drone.overlay = "survey: photo taken, planning"
                return rgb, alt, state
            m, cm = color_masks(rgb), calibration_candidates(rgb)
            print(f"  not all of the field yet (no-go {int(m['red'].sum())}, fence {int(m['blue'].sum())} pixels,"
                  f" square colours seen {sum(bool(cm[n]) for n in calib)} of 3)", flush=True)
        else:
            print("  the downward camera sent no image", flush=True)
        alt += step
    return None, None, state


# --------------------------------------------------------------------------- 2-3. metres and segmentation

def hsv(img):
    a = img.astype(float) / 255.0
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    mx, mn = a.max(-1), a.min(-1)
    diff = mx - mn + 1e-9
    h = np.where(mx == r, ((g - b) / diff) % 6, np.where(mx == g, (b - r) / diff + 2, (r - g) / diff + 4)) * 60
    s = np.where(mx > 0, diff / (mx + 1e-9), 0)
    return h, s, mx


def color_masks(img):
    h, s, v = hsv(img)
    vivid = (s > 0.45) & (v > 0.3)
    # no-go blocks in direct light come out pale pink in QLabs (saturation about 0.4), so red accepts
    # paler colours than the others; the grey-blue floor has a different hue, so it stays out
    red = (s > 0.28) & (v > 0.5) & ((h < 12) | (h > 335))
    tree = (s > 0.45) & (v > 0.12) & (h > 75) & (h < 160)        # trees: saturated green (pale grass stays free)
    water = (s > 0.55) & (v > 0.35) & (h > 190) & (h < 250)      # lakes: same hue as the floor, far more saturated
    red = red | tree | water
    # the wooden fence: brown, darker than the yellow calibration square and the hay outside the field.
    # From 20 m up the walls are a pixel or two wide and blend with the floor (paler, more yellow), so the
    # bounds are loose: the yellow square (hue about 64) and the hay (saturation about 0.1) still stay out
    wood = (s > 0.25) & (v > 0.15) & (v < 0.8) & (h > 16) & (h < 55)
    return {"red": red, "blue": wood,
            "cyan": vivid & (h > 172) & (h < 198), "magenta": vivid & (h > 285) & (h < 330),
            "yellow": vivid & (h > 40) & (h < 70)}


def largest_blob_centroid(mask):
    import cv2
    n, lab, stats, cent = cv2.connectedComponentsWithStats(mask.astype(np.uint8), 8)
    if n < 2:
        return None
    k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return cent[k]                                            # (u, v) = (column, row)


CALIB_SIZE_M = 0.5          # side of each calibration square (field_scene.place_calibration)


def calibration_candidates(rgb, keep=30):
    """Blobs that could be a calibration square, by hue only, since QLabs lighting washes colours out
    (a cyan square can come out with saturation 0.2). Lakes and hay can share these hues, so this returns
    up to `keep` blobs per colour and locate_calibration picks the three that fit together."""
    import cv2
    h, s, v = hsv(rgb)
    tinted = (s > 0.12) & (v > 0.12)
    # wide hue windows: coloured light (dusk) shifts hues; the shape and size test picks the right blobs
    hue = {"cyan": (h > 150) & (h < 205), "magenta": (h > 270) & (h < 345), "yellow": (h > 30) & (h < 75)}
    out = {}
    for name, m in hue.items():
        blobs = []
        for s_min in (0.12, 0.3, 0.5, 0.7):              # a square is the most saturated thing of its hue, so a
            mm = m & tinted & (s > s_min)                 # higher threshold splits it from tinted grass or water
            blobs += _square_blobs(rgb, mm, cv2)
        uniq = []
        for b_ in sorted(blobs, key=lambda b_: -b_["area"]):
            if all(math.dist(b_["c"], u["c"]) > 2 for u in uniq):
                uniq.append(b_)
        out[name] = uniq[:keep]
    return out


def _square_blobs(rgb, mask, cv2):
    n, lab, stats, cent = cv2.connectedComponentsWithStats(mask.astype(np.uint8), 8)
    blobs = []
    if True:
        for k in range(1, n):
            area = int(stats[k, cv2.CC_STAT_AREA])
            w, hh = stats[k, cv2.CC_STAT_WIDTH], stats[k, cv2.CC_STAT_HEIGHT]
            if area < 3 or max(w, hh) > 3 * min(w, hh) + 2 or area < 0.4 * w * hh:
                continue                                      # not square-ish
            x0, y0 = stats[k, 0], stats[k, 1]
            sub = lab[y0:y0 + hh, x0:x0 + w] == k
            pix = rgb[y0:y0 + hh, x0:x0 + w][sub].astype(float) / 255.0
            blobs.append({"c": cent[k], "area": area, "rgb": pix.mean(axis=0), "box": (x0, y0, w, hh)})
    return sorted(blobs, key=lambda b: -b["area"])[:40]


def locate_calibration(rgb, calib, max_stretch=0.1):
    """The three calibration squares and the pixel-to-metre map they give. Of all the candidate blobs it
    takes the three whose map is closest to a plain rotation and zoom (no stretch or slant) and whose size
    matches a 0.5 m square. Returns None when no three blobs fit."""
    import itertools
    cand = calibration_candidates(rgb)
    names = list(calib)
    if any(not cand[n] for n in names):
        return None
    dst = np.array([calib[n] for n in names], float)
    best = None
    for combo in itertools.product(*[cand[n] for n in names]):
        src = np.array([[b["c"][0], b["c"][1], 1.0] for b in combo])
        try:
            A = np.linalg.solve(src, dst).T
        except np.linalg.LinAlgError:
            continue
        sv = np.linalg.svd(A[:, :2], compute_uv=False)
        if sv[1] <= 0:
            continue
        stretch = math.log(sv[0] / sv[1])
        m2 = abs(np.linalg.det(A[:, :2]))                    # square metres per pixel
        size = np.mean([abs(math.log(max(b["area"], 1) * m2 / CALIB_SIZE_M ** 2)) for b in combo])
        same = float(np.std([math.log(max(b["area"], 1)) for b in combo]))  # the squares are all one size
        if same > 0.5 or size > 1.0:                          # sizes don't match 0.5 m squares
            continue
        box = field_box_px(A, calib)                          # the squares mark out the field, so that square
        h_, w_ = rgb.shape[:2]                                # has to lie (nearly) inside the photo
        if (box[:, 0] < -0.05 * w_).any() or (box[:, 0] > 1.05 * w_).any() or \
                (box[:, 1] < -0.05 * h_).any() or (box[:, 1] > 1.05 * h_).any():
            continue
        score = 20 * stretch + 0.3 * size + 0.3 * same
        if best is None or score < best[0]:
            best = (score, stretch, A, combo)
    if best is None or best[1] > max_stretch:
        return None
    return {"A": best[2], "blobs": dict(zip(names, best[3])), "stretch": best[1]}


def lighting_fit(blobs, extra=()):
    """The light changes every colour channel by a gain and an offset: seen_c = a_c * true_c + b_c (QLabs mixes
    in white; dusk dims and tints). Fitted per channel on the three squares, whose true colours are known, so
    the photo can be turned back towards the scene's own colours. Returns arrays a, b (one per channel)."""
    true = np.array([fs.CALIBRATION[n] for n in blobs] + [t for t, _ in extra], float)
    seen = np.array([blobs[n]["rgb"] for n in blobs] + [s for _, s in extra], float)
    use = np.ones(len(true), bool)
    for _ in range(2):                                         # drop a reference that doesn't fit (glare on it)
        fit = [np.polyfit(true[use, c], seen[use, c], 1) for c in range(3)]
        res = np.abs(np.stack([np.polyval(fit[c], true[:, c]) - seen[:, c] for c in range(3)], 1)).max(1)
        worst = int(np.argmax(np.where(use, res, -1)))
        if res[worst] < 0.06 or use.sum() <= 3:
            break
        use[worst] = False
    a, b = np.ones(3), np.zeros(3)
    for c in range(3):
        ac, bc = fit[c]
        if 0.05 < ac < 1.5:
            a[c], b[c] = ac, bc
    return a, b


def pixel_to_world(masks, calib):
    """Affine map from pixel (u, v) to world (x, y), fitted to the three calibration squares."""
    src, dst = [], []
    for name, xy in calib.items():
        c = largest_blob_centroid(masks[name])
        if c is None:
            raise SystemExit(f"The {name} calibration square is not in the photo.")
        src.append([c[0], c[1], 1.0])
        dst.append(xy)
    A = np.linalg.solve(np.array(src), np.array(dst)).T      # 2 x 3
    return A


def apply(A, u, v):
    return A[0, 0] * u + A[0, 1] * v + A[0, 2], A[1, 0] * u + A[1, 1] * v + A[1, 2]


def inverse(A):
    M = np.vstack([A, [0, 0, 1]])
    return np.linalg.inv(M)[:2]


def wall_pixels(blue, keep_share=0.05):
    """Blue pixels that belong to the walls: drops small specks (the floor's grid lines can look blue)."""
    import cv2
    # from 20 m up a wall breaks into many short dashes, so pieces a few pixels apart are joined first;
    # a piece of wall then belongs to its whole wall, and only specks far from any wall are dropped
    joined = cv2.dilate(blue.astype(np.uint8), np.ones((7, 7), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(joined, 8)
    if n < 2:
        return blue
    area = stats[1:, cv2.CC_STAT_AREA]
    keep = 1 + np.flatnonzero(area >= keep_share * area.max())
    return blue & np.isin(lab, keep)


def fence_from_walls(blue, erode_px=0):
    """Closes the blue walls, fills what they enclose, and returns the outline as a pixel polygon."""
    import cv2
    h, w = blue.shape
    pts = np.column_stack(np.nonzero(blue)[::-1]).astype(np.int32)
    if len(pts) < 50:
        raise ValueError("no fence found in the overview photo")
    hull_area = cv2.contourArea(cv2.convexHull(pts))
    c = None
    for k in (7, 11, 17, 25):                                # close gaps in the walls, more if needed
        walls = cv2.morphologyEx(blue.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((k, k), np.uint8))
        walls = cv2.dilate(walls, np.ones((3, 3), np.uint8))
        flood = walls.copy()
        ff = np.zeros((h + 2, w + 2), np.uint8)
        cv2.floodFill(flood, ff, (0, 0), 2)
        inside = ((flood == 0) | (walls == 1)).astype(np.uint8)
        cnts, _ = cv2.findContours(inside, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if cnts:
            c = max(cnts, key=cv2.contourArea)
            if cv2.contourArea(c) > 0.6 * hull_area:         # the walls closed: the field is filled in
                break
            c = None
    if c is None:                                            # walls never closed: use their convex hull
        c = cv2.convexHull(pts)
        inside = np.zeros((h, w), np.uint8)
        cv2.fillPoly(inside, [c.reshape(-1, 2)], 1)
    if erode_px > 0:                                         # keep a safety margin inside the walls
        k = 2 * int(round(erode_px)) + 1
        inside = cv2.erode(inside.astype(np.uint8), np.ones((k, k), np.uint8))
        cnts, _ = cv2.findContours(inside, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if cnts:
            c = max(cnts, key=cv2.contourArea)
    poly = cv2.approxPolyDP(c, 0.004 * cv2.arcLength(c, True), True)[:, 0, :]
    return poly.astype(float), inside.astype(bool)


def build_planner_inputs(img, calib, scale, margin_m=1.0, fence_margin_m=None, camera_alt=None):
    """Turns the photo into what the planner takes: a no-go mask and a fence polygon in field units.
    camera_alt: height of the camera above the ground (m) for a real 3D photo, None for a drawn one."""
    masks, A = photo_masks(img, calib)
    return inputs_from_masks(masks, A, scale, margin_m, fence_margin_m, camera_alt=camera_alt,
                             centre_px=(img.shape[1] / 2, img.shape[0] / 2))


def photo_masks(img, calib):
    """No-go ("red") and fence ("blue") pixels of one photo, inside the calibration square, the pixel-to-metre
    map A, and "glare": washed-out pixels where the photo can't tell anything."""
    import cv2
    found = locate_calibration(img, calib)
    if found is None:
        raise SystemExit("The three calibration squares are not all in the photo.")
    A = found["A"]
    h_, s_, v_ = hsv(img)
    washed = (v_ > 0.86) & (s_ < 0.16)
    fit_on = {}
    for name, blob in found["blobs"].items():                 # a square caught in glare can't measure the light
        x0, y0, w, hh = blob["box"]
        win = washed[max(0, y0 - 3):y0 + hh + 3, max(0, x0 - 3):x0 + w + 3]
        if win.size == 0 or win.mean() < 0.3:
            fit_on[name] = blob
    a_l, b_l = lighting_fit(fit_on if len(fit_on) >= 2 else found["blobs"])   # undo the light
    clean = (np.clip((img.astype(float) / 255.0 - b_l) / a_l, 0, 1) * 255).astype(np.uint8)
    if float(np.min(a_l)) < 0.5 and float(np.max(b_l)) < 0.3:   # dark photo: undoing the light also blows up the
        clean = cv2.medianBlur(clean, 3)                      # sensor noise, so smooth it first
    masks = color_masks(clean)
    if SEGMENTER == "model":                                  # case 19's learned model for the no-go pixels
        seg = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "19_learned_segmentation")
        if seg not in sys.path:
            sys.path.insert(0, seg)
        import learned_seg as ls
        net = ls.Net.load(ls.MODEL)
        F = ls.features(clean, img)
        masks["red"] = net.prob(F.reshape(-1, F.shape[-1])).reshape(img.shape[:2]) > 0.5
    keep = np.zeros(img.shape[:2], np.uint8)                  # only look inside the calibration square
    cv2.fillPoly(keep, [np.round(field_box_px(A, calib)).astype(np.int32)], 1)
    for blob in found["blobs"].values():                      # and not at the squares themselves
        x0, y0, w, hh = blob["box"]
        keep[max(0, y0 - 4):y0 + hh + 4, max(0, x0 - 4):x0 + w + 4] = 0
    for name in ("red", "blue"):
        masks[name] = masks[name] & keep.astype(bool)
    masks["glare"] = cv2.dilate(washed.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
    return masks, A


def inputs_from_masks(masks, A, scale, margin_m=1.0, fence_margin_m=None, camera_alt=None, centre_px=None):
    """Planner inputs from no-go and fence pixels and the pixel-to-metre map A (one photo, or several merged)."""
    import cv2
    masks = dict(masks)
    shape = masks["red"].shape
    m_per_px = math.sqrt(abs(np.linalg.det(A[:, :2])))
    if fence_margin_m is None:          # safety margin inside the walls found in the photo
        fence_margin_m = 0.04 if (camera_alt and FENCE_HEIGHT_M > 0) else 0.12
    masks["blue"] = wall_pixels(masks["blue"])
    poly_px, inside = fence_from_walls(masks["blue"], erode_px=fence_margin_m / m_per_px)
    fx_m, fy_m = apply(A, poly_px[:, 0], poly_px[:, 1])
    if FENCE_HEIGHT_M > 0 and camera_alt and centre_px is not None and camera_alt > FENCE_HEIGHT_M:
        # the photo is a perspective view: the top of the fence, FENCE_HEIGHT_M up, shows further out than its
        # foot by (distance from the point under the camera) x height / camera height. The squares that turn
        # pixels into metres lie on the ground, so the fence is pulled back towards that point.
        nx, ny = apply(A, np.array([centre_px[0]]), np.array([centre_px[1]]))
        k = 1.0 - FENCE_HEIGHT_M / camera_alt
        fx_m, fy_m = nx[0] + (fx_m - nx[0]) * k, ny[0] + (fy_m - ny[0]) * k
    origin = np.array([fx_m.min() - margin_m, fy_m.min() - margin_m])
    extent = max(fx_m.max() - fx_m.min(), fy_m.max() - fy_m.min()) + 2 * margin_m
    field_size = int(math.ceil(extent / scale))
    hp.field_size = field_size
    n = field_size * hp.pixels_per_unit
    red = cv2.morphologyEx(masks["red"].astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))  # specks out
    red = cv2.dilate(red, np.ones((3, 3), np.uint8)).astype(bool)
    cols, rows = np.meshgrid(np.arange(n), np.arange(n))
    fxu = (cols + 0.5) / hp.pixels_per_unit
    fyu = field_size - (rows + 0.5) / hp.pixels_per_unit
    wx, wy = origin[0] + fxu * scale, origin[1] + fyu * scale
    Ai = inverse(A)
    u, v = apply(Ai, wx, wy)
    ui, vi = np.round(u).astype(int), np.round(v).astype(int)
    ok = (ui >= 0) & (ui < shape[1]) & (vi >= 0) & (vi < shape[0])
    mask = np.zeros((n, n), bool)
    mask[ok] = red[vi[ok], ui[ok]]
    fence_x = np.r_[(fx_m - origin[0]) / scale, (fx_m[0] - origin[0]) / scale]
    fence_y = np.r_[(fy_m - origin[1]) / scale, (fy_m[0] - origin[1]) / scale]
    # the photo's fence comes out a few cm too big (hence fence_margin_m), so the clearance is added on top
    pfx, pfy = shrink_polygon(fence_x, fence_y, FENCE_CLEARANCE_M / scale, field_size)
    return {"mask": mask, "fence_x": fence_x, "fence_y": fence_y, "origin": origin, "field_size": field_size,
            "A": A, "masks": masks, "poly_px": poly_px, "plan_fence_x": pfx, "plan_fence_y": pfy}


SEGMENTER = "colour"        # "colour" thresholds, or case 19's learned "model" (--segmenter)
EDGE_STOPS = True           # hexagons whose centre is inside the fence but too close to it get a stop pulled inward
FENCE_HEIGHT_M = 0.6        # fence height (m) to correct the overview photo's perspective for; 0 = off.
                            # The wooden fence is 0.6 m: from 20 m its top shows about 0.2 m further out than
                            # its foot; without the correction some edge stops sit under the clearance
FENCE_CLEARANCE_M = 0.3     # a hexagon centre must be this far inside the fence, or the hexagon counts as no-go:
                            # about the QDrone 2's half-width plus how far it drifts while it holds a photo


def shrink_polygon(fx, fy, d_units, field_size):
    """The fence polygon moved inwards by d field units (raster erosion at 1/10 unit)."""
    import cv2
    if d_units <= 0:
        return np.asarray(fx), np.asarray(fy)
    ppu = hp.pixels_per_unit
    n = int(field_size * ppu) + 2
    img = np.zeros((n, n), np.uint8)
    cv2.fillPoly(img, [np.round(np.stack([np.asarray(fx) * ppu, (field_size - np.asarray(fy)) * ppu], 1)).astype(np.int32)], 1)
    k = 2 * int(round(d_units * ppu)) + 1
    img = cv2.erode(img, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    cs, _ = cv2.findContours(img, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cs:
        return np.asarray(fx), np.asarray(fy)
    c = max(cs, key=cv2.contourArea)
    c = cv2.approxPolyDP(c, 0.004 * cv2.arcLength(c, True), True)[:, 0, :].astype(float)
    x, y = c[:, 0] / ppu, field_size - c[:, 1] / ppu
    return np.r_[x, x[0]], np.r_[y, y[0]]


# --------------------------------------------------------------------------- 4. plan

def sector_flights(dist, px, py, base, beta, battery, reserve, m_start, offsets=12, m_min=1, m_max=None):
    """Cluster first, route second: cut the hexagons into m pie slices around the base with the same number
    of hexagons each, and plan one energy tour per slice. A slice too big for one battery is cut along its own
    tour into flights that each fit, so every flight still stays inside its slice. Tries m_start - 1 up to
    m_max slices and 12 starting angles; keeps the fewest flights, then the least energy. Flights stay compact
    and don't cross each other."""
    usable = battery * (1 - reserve)
    others = np.array([i for i in range(len(dist)) if i != base])
    ang = np.arctan2(py[others] - py[base], px[others] - px[base])
    best = None
    top = max(m_start, m_min) + 4 if m_max is None else max(m_max, max(m_start, m_min) + 4)
    for m in range(max(1, m_start - 1, m_min), top):
        if best is not None and m > best[0][0]:
            break                                    # more slices than the best plan's flights can't win
        n_off = offsets if m <= max(m_start, m_min) + 3 else max(1, offsets // 3)   # fewer angles further out
        for off in np.linspace(0, 2 * np.pi, n_off, endpoint=False):
            members = others[np.argsort((ang - off) % (2 * np.pi))]
            flights = []
            for g in np.array_split(members, m):
                idx = [base] + [int(i) for i in g]
                sub = dist[np.ix_(idx, idx)]
                sx, sy = px[idx], py[idx]
                o = hp.improve_tour(hp.solve_tsp_nearest_neighbor(sub, 0), sub)
                o = hp.energy_two_opt(o, sub, sx, sy, beta)
                k = o.index(0)
                o = o[k:] + o[:k]
                e, _ = hp.tour_energy(o, sub, sx, sy, beta)
                if e <= usable:
                    pieces = [{"order": o, "energy": float(e), "length": hp.calculate_total_distance(o, sub),
                               "waypoints": len(g)}]
                else:                                # too big for one battery: cut its tour into flights
                    pieces = hp.energy_battery_split(o, sub, sx, sy, 0, beta, battery, reserve)
                    if not pieces:
                        flights = None
                        break
                for f in pieces:
                    flights.append({"order": [idx[i] for i in f["order"]], "energy": float(f["energy"]),
                                    "length": float(f["length"]), "waypoints": f["waypoints"]})
            if flights:
                key = (len(flights), sum(f["energy"] for f in flights))
                if best is None or key < best[0]:
                    best = (key, flights)
    return best[1] if best else []


def area_tour(idx, dist, px, py, rot):
    """Tour of one area from its pad (idx[0]) in neat lawnmower rows: rows along each of the grid's three
    directions, each polished by 2-opt and Or-opt on distance; keeps the shortest. Returns positions in idx."""
    sub = dist[np.ix_(idx, idx)]
    sx, sy = px[idx], py[idx]
    best = None
    for r in (rot, rot + 60, rot + 120):
        o = hp.boustrophedon_order(list(range(len(idx))), sx, sy, r, 0)
        o = hp.improve_tour(o, sub)
        q = o.index(0)
        o = o[q:] + o[:q]
        length = hp.calculate_total_distance(o, sub)
        if best is None or length < best[0]:
            best = (length, o)
    return best[1]


def pad_area_flights(dist, px, py, homes, beta, battery, reserve, iters=80, rot=0.0):
    """Pads spread out, one area per drone: every hexagon goes to the pad it is nearest to by flying distance,
    with the areas evened out to the same number of hexagons, and each area is flown from its own pad. An area
    too big for one battery is cut along its own tour into flights that each fit, so flights stay inside their
    area and a drone doesn't cross the others' hexagons on its way out and back. Each flight keeps its pad."""
    n, k = len(dist), len(homes)
    d_home = dist[:, homes]
    target, lam, step = n / k, np.zeros(k), 0.05 * float(np.median(d_home))
    for _ in range(iters):
        lab = np.argmin(d_home + lam, axis=1)
        lab[homes] = np.arange(k)
        lam += step * (np.bincount(lab, minlength=k) - target) / target
    flights = []
    for j, h in enumerate(homes):
        idx = [h] + [int(i) for i in np.flatnonzero(lab == j) if i != h]
        sub = dist[np.ix_(idx, idx)]
        sx, sy = px[idx], py[idx]
        o = area_tour(idx, dist, px, py, rot)                 # lawnmower rows: neighbour to neighbour
        e, _ = hp.tour_energy(o, sub, sx, sy, beta)
        if e <= battery * (1 - reserve):
            pieces = [{"order": o, "energy": float(e), "length": hp.calculate_total_distance(o, sub),
                       "waypoints": len(idx) - 1}]
        else:
            pieces = hp.energy_battery_split(o, sub, sx, sy, 0, beta, battery, reserve)
            if not pieces:
                return []
        for q, f in enumerate(pieces):
            order = [idx[i] for i in f["order"]] + ([h] if q == 0 else [])   # the pad's own hexagon: photo first
            flights.append({"order": order, "energy": float(f["energy"]), "length": float(f["length"]),
                            "waypoints": f["waypoints"] + (1 if q == 0 else 0), "home": j})
    return flights


def spiral_order(nodes, adj, x, y, start_idx):
    """Outer to inner: the ring of hexagons along the edge first (in order around the field), then the next
    ring in, and so on. Rings come from a breadth-first search inward from the edge hexagons."""
    pos = {n: i for i, n in enumerate(nodes)}
    depth = {}
    frontier = [n for n in nodes if len([m for m in adj[n] if m in pos]) < 6]
    for n in frontier:
        depth[n] = 0
    while frontier:
        nxt = []
        for n in frontier:
            for m in adj[n]:
                if m in pos and m not in depth:
                    depth[m] = depth[n] + 1
                    nxt.append(m)
        frontier = nxt
    cx, cy = np.mean([x[n] for n in nodes]), np.mean([y[n] for n in nodes])
    order, ccw = [], True
    for d in sorted(set(depth.values())):
        ring = [n for n in nodes if depth.get(n) == d]
        ring.sort(key=lambda n: math.atan2(y[n] - cy, x[n] - cx), reverse=not ccw)
        if order:                                    # start each ring next to where the last one ended
            last = order[-1]
            k = int(np.argmin([math.hypot(x[n] - x[last], y[n] - y[last]) for n in ring]))
            ring = ring[k:] + ring[:k]
        order.extend(ring)
    order += [n for n in nodes if n not in depth]
    order = [pos[n] for n in order]
    s_ = order.index(start_idx)
    return order[s_:] + order[:s_]


def nearest_on_polygon(px, py, fx, fy):
    """The point of the polygon's outline closest to (px, py)."""
    best, bx, by = np.inf, px, py
    for i in range(len(fx) - 1):
        ax, ay, ex, ey = fx[i], fy[i], fx[i + 1], fy[i + 1]
        dx, dy = ex - ax, ey - ay
        t = 0.0 if dx == dy == 0 else min(1.0, max(0.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
        qx, qy = ax + t * dx, ay + t * dy
        d = math.hypot(px - qx, py - qy)
        if d < best:
            best, bx, by = d, qx, qy
    return bx, by, best


def add_edge_stops(graph, comp, mask, plan_fx, plan_fy, outer_fx, outer_fy, max_shift=None):
    """Hexagons whose centre is inside the fence but closer to it than the clearance get a photo stop too: the
    nearest point that is far enough inside (on the planning fence), at most max_shift away from the centre.
    From the flying height one photo still covers the whole hexagon from there. Returns how many were added."""
    r = hp.radius
    max_shift = r if max_shift is None else max_shift
    gx, gy = np.asarray(graph["grid_x"]), np.asarray(graph["grid_y"])
    fx, fy = np.asarray(plan_fx, float), np.asarray(plan_fy, float)
    ox, oy = np.asarray(outer_fx, float), np.asarray(outer_fy, float)
    ins_outer = hp.points_in_polygon(gx, gy, ox, oy)
    ins_plan = hp.points_in_polygon(gx, gy, fx, fy)
    cand = np.flatnonzero(ins_outer & ~ins_plan)
    x, y = list(graph["x"]), list(graph["y"])
    cx = list(graph.get("cx", x)), list(graph.get("cy", y))
    cx, cy = list(cx[0]), list(cx[1])
    adj = graph["adj"]
    step = math.sqrt(3) * r
    cxm, cym = np.mean(fx[:-1]), np.mean(fy[:-1])
    added = 0
    for g_ in cand:
        hx, hy = float(gx[g_]), float(gy[g_])
        if hp.cell_nogo_fraction(mask, hx, hy) >= hp.nogo_cell_fraction or hp.mask_value(mask, hx, hy):
            continue
        qx, qy, d = nearest_on_polygon(hx, hy, fx, fy)
        if d > max_shift:
            continue
        k = 0.1 * r / max(1e-9, math.hypot(cxm - qx, cym - qy))    # a little inside, not on the line
        qx, qy = qx + (cxm - qx) * k, qy + (cym - qy) * k
        if hp.mask_value(mask, qx, qy):
            continue
        links = {}
        for b in list(comp):
            dd = math.hypot(x[b] - qx, y[b] - qy)
            if 0 < dd < step * 1.35 and not hp.segment_crosses_mask(mask, qx, qy, x[b], y[b]):
                links[b] = dd
        if not links:
            continue
        n = len(x)
        x.append(qx), y.append(qy), cx.append(hx), cy.append(hy)
        adj.append({})
        for b, dd in links.items():
            adj[n][b] = dd
            adj[b][n] = dd
        comp.add(n) if isinstance(comp, set) else comp.append(n)
        added += 1
    graph["x"], graph["y"], graph["cx"], graph["cy"] = np.array(x), np.array(y), np.array(cx), np.array(cy)
    graph["edge_stops"] = added
    return added


def plan(mask, fence_x, fence_y, budget=250, battery=180.0, beta=2.0, reserve=0.2, base_near=None, view=None,
         min_flights=1, outer_fence=None, homes=None):
    """base_near: (x, y) in field units where the drones' pads already are; the base is then the hexagon
    nearest to it. view: a PlanView that is told about every step. min_flights: at least this many flights
    (one per drone), so no drone waits on its pad when the battery alone would give fewer."""
    if view is not None:                                     # report the grid search as it improves
        orig_b, orig_l, orig_s = hp.build_waypoint_graph, hp.largest_component, hp.placement_search
        st = {"graph": None, "best": -1, "tries": 0, "method": ""}

        def b_(*args, **kw):
            st["graph"] = orig_b(*args, **kw)
            return st["graph"]

        def l_(adj):
            comp = orig_l(adj)
            g = st["graph"]
            if g is not None and adj is g["adj"]:
                st["tries"] += 1
                if len(comp) > st["best"]:
                    st["best"] = len(comp)
                    view.grid_found(g, comp, st["method"], st["tries"])
            return comp

        def s_(mask_, fx_, fy_, method, *args, **kw):
            st["method"], st["best"] = method, -1
            return orig_s(mask_, fx_, fy_, method, *args, **kw)

        hp.build_waypoint_graph, hp.largest_component, hp.placement_search = b_, l_, s_
    if outer_fence is not None and EDGE_STOPS:              # the search counts each placement's edge stops too
        def extra(g, comp_):
            g2 = dict(g, x=np.array(g["x"]), y=np.array(g["y"]), adj=[dict(a) for a in g["adj"]])
            return add_edge_stops(g2, set(comp_), mask, fence_x, fence_y, outer_fence[0], outer_fence[1])
        hp.PLACEMENT_EXTRA = extra
    try:
        best, searches, _ = hp.optimize_grid_placement(mask, fence_x, fence_y, budget)
    finally:
        hp.PLACEMENT_EXTRA = None
        if view is not None:
            hp.build_waypoint_graph, hp.largest_component, hp.placement_search = orig_b, orig_l, orig_s
    graph, comp, adj = best["graph"], best["comp"], best["adj"]
    if outer_fence is not None and EDGE_STOPS:              # hexagons by the fence: a stop pulled inward
        comp = set(comp)
        k_ = add_edge_stops(graph, comp, mask, fence_x, fence_y, outer_fence[0], outer_fence[1])
        adj = graph["adj"]
        print(f"edge stops: {k_} hexagons by the fence get a stop pulled inside the clearance", flush=True)
    x, y = graph["x"], graph["y"]
    nodes = list(comp)
    dist, prev = hp.all_pairs_shortest(adj, nodes)
    far = np.isinf(dist)
    px_, py_ = x[nodes], y[nodes]
    dist[far] = np.hypot(px_[:, None] - px_[None, :], py_[:, None] - py_[None, :])[far]
    if view is not None:
        view.grid_found(graph, comp, "best of the three searches", st["tries"])
    if base_near is not None:                                # next to the pads that are already there
        base_idx = int(np.argmin(np.hypot(px_ - base_near[0], py_ - base_near[1])))
    else:
        base_idx = int(np.argmin(dist.max(axis=1)))
    nn = hp.improve_tour(hp.solve_tsp_nearest_neighbor(dist, base_idx), dist)
    rot = graph["placement"]["rotation"]
    bou = hp.improve_tour(hp.boustrophedon_order(nodes, x, y, rot, base_idx), dist)
    spi = hp.improve_tour(spiral_order(nodes, adj, x, y, base_idx), dist)
    names = ["nearest neighbour", "lawnmower", "spiral (outer to inner)"]
    candidates = [hp.energy_two_opt(o, dist, px_, py_, beta) for o in (nn, bou, spi)]
    energies = [hp.tour_energy(o, dist, px_, py_, beta)[0] for o in candidates]
    pick = int(np.argmin(energies))
    e_order = candidates[pick]
    print("tours: " + ", ".join(f"{n} {e:.0f}" for n, e in zip(names, energies)) + f"; using {names[pick]}",
          flush=True)
    if view is not None:
        tours = []
        for n_, e_, o_ in zip(names, energies, candidates):
            r_ = hp.expand_tour(o_, nodes, prev)
            tours.append((n_, e_, x[r_], y[r_]))
        view.tours_done(tours, pick)
    split = hp.energy_battery_split(e_order, dist, px_, py_, base_idx, beta, battery, reserve)
    same_rounds = -(-len(split) // min_flights) * min_flights + 1 if min_flights > 1 else None
    sectors = sector_flights(dist, px_, py_, base_idx, beta, battery, reserve, max(1, len(split), min_flights),
                             m_min=min_flights, m_max=same_rounds)   # several drones: try as many slices as
                                                                     # still fit in the same number of rounds
    score = lambda fl: (len(fl), sum(f["energy"] for f in fl)) if fl else (np.inf, np.inf)
    rounds = lambda fl: -(-len(fl) // max(1, min_flights)) if fl else np.inf
    if len(split) < min_flights and sectors:                 # more drones than flights: one pie slice each
        method = "sectors"
    elif min_flights > 1 and sectors and rounds(sectors) <= rounds(split):
        method = "sectors"                                   # drones fly at once: same number of rounds, so take
                                                             # the pie slices, whose flights don't cross each other
    else:
        method = "sectors" if score(sectors) < score(split) else "tour split"
    flights = sectors if method == "sectors" else split
    if homes:                                                # pads spread out: one area per drone, from its own pad
        hidx = [int(np.argmin(np.hypot(px_ - hx, py_ - hy))) for hx, hy in homes]
        areas = (pad_area_flights(dist, px_, py_, hidx, beta, battery, reserve, rot=rot)
                 if len(set(hidx)) == len(hidx) else [])
        print(f"pads spread out: one area per pad {len(areas)} flights, energy "
              f"{sum(f['energy'] for f in areas):.0f}" + ("" if areas else " (no plan: using the slices)"), flush=True)
        if areas:
            flights, method = areas, "one area per pad"
    print(f"flights: one tour cut into pieces {len(split)} flights, energy {score(split)[1]:.0f}; "
          f"pie slices {len(sectors)} flights, energy {score(sectors)[1]:.0f}"
          + (f" ({rounds(split)} vs {rounds(sectors)} rounds for {min_flights} drones)" if min_flights > 1 else "")
          + f"; using {method}", flush=True)
    for f in flights:
        f["route"] = hp.expand_tour(f["order"], nodes, prev)
        f["stops"] = [nodes[i] for i in f["order"]]
    if view is not None:
        view.flights_done([(x[f["route"]], y[f["route"]]) for f in flights], (x[nodes[base_idx]], y[nodes[base_idx]]),
                          method)
    return {"graph": graph, "comp": comp, "flights": flights, "base": nodes[base_idx], "searches": searches,
            "tour_length": hp.calculate_total_distance(e_order, dist), "count": len(comp),
            "tour_method": names[pick], "tours_compared": {n: round(e, 1) for n, e in zip(names, energies)},
            "flight_method": method, "compare": {"tour split": [len(split), round(score(split)[1], 1)],
                                                 "sectors": [len(sectors), round(score(sectors)[1], 1)]}}


def hex_layers(p, origin, scale):
    """Hexagon centres in metres that the plan leaves out: no-go ones, and free ones it can't reach."""
    g = p["graph"]
    ax, ay, nogo = np.asarray(g["all_x"]), np.asarray(g["all_y"]), np.asarray(g["all_nogo"], bool)
    fx, fy = np.asarray(g.get("fence_x", [])), np.asarray(g.get("fence_y", []))
    to_m = lambda xs, ys: [[round(float(origin[0] + u * scale), 3), round(float(origin[1] + v * scale), 3)]
                           for u, v in zip(xs, ys)]
    inside = np.ones(len(ax), bool)
    if "inside" in g:
        inside = np.asarray(g["inside"], bool)
    comp = set(int(n) for n in p["comp"])
    gx, gy = np.asarray(g["x"]), np.asarray(g["y"])
    skipped = [n for n in range(len(gx)) if n not in comp]
    return {"nogo_m": to_m(ax[nogo & inside], ay[nogo & inside]), "skipped_m": to_m(gx[skipped], gy[skipped])}


def flights_for_drone(p, origin, scale):
    """The planned flights as the case 12 controller takes them: points in metres, hover at new stops."""
    x, y = p["graph"]["x"], p["graph"]["y"]
    out = []
    for f in p["flights"]:
        route = list(f["route"])
        if route[-1] != route[0]:
            route.append(route[0])
        todo = set(f["stops"][1:])
        pts = []
        for n in route:
            pts.append((origin[0] + x[n] * scale, origin[1] + y[n] * scale, n in todo))
            todo.discard(n)
        if f.get("home") is not None and pts[0][2]:         # the pad's own hexagon is a photo stop, but the
            pts.insert(0, pts[0][:2] + (False,))             # controller replaces a flight's first point with the
            route.insert(0, route[0])                        # pad: start from a copy of it instead
        cxs, cys = p["graph"].get("cx", x), p["graph"].get("cy", y)
        out.append({"points": pts, "nodes": route, "planned_length_m": f["length"] * scale,
                    "centres": [(origin[0] + cxs[n] * scale, origin[1] + cys[n] * scale) for n in route],
                    "planned_energy": f["energy"], "stops": len(f["stops"]) - 1, "home": f.get("home")})
    return out


# --------------------------------------------------------------------------- checks against the truth

def fence_clearance(field, scale, missions):
    """How far the planned photo stops are from the real fence: the closest one, and how many are outside it or
    closer than FENCE_CLEARANCE_M."""
    edges, _, _ = fs.field_geometry(field, scale)
    fx = np.array([e[0][0] for e in edges] + [edges[0][0][0]])
    fy = np.array([e[0][1] for e in edges] + [edges[0][0][1]])
    pts = np.array([q[:2] for m in missions for q in m["points"] if q[2]])
    if not len(pts):
        return {}
    d = np.full(len(pts), np.inf)
    for (x0, y0), (x1, y1) in edges:
        dx, dy = x1 - x0, y1 - y0
        t = np.clip(((pts[:, 0] - x0) * dx + (pts[:, 1] - y0) * dy) / max(dx * dx + dy * dy, 1e-12), 0, 1)
        d = np.minimum(d, np.hypot(pts[:, 0] - x0 - t * dx, pts[:, 1] - y0 - t * dy))
    inside = hp.points_in_polygon(pts[:, 0], pts[:, 1], fx, fy)
    return {"photo_stops": int(len(pts)), "outside_fence": int((~inside).sum()),
            "closer_than_clearance": int((inside & (d < FENCE_CLEARANCE_M)).sum()),
            "closest_m": round(float(np.min(np.where(inside, d, -d))), 3), "clearance_m": FENCE_CLEARANCE_M}


def check(field, scale, inp):
    """How well the photo matched the scene: no-go blocks found, fence overlap (IoU)."""
    edges, cells, r = fs.field_geometry(field, scale)
    A, img_masks = inp["A"], inp["masks"]
    Ai = inverse(A)
    red = img_masks["red"]
    m_per_px = float(np.sqrt(abs(np.linalg.det(A[:, :2]))))
    w = max(1, int(0.5 * r * math.sqrt(3) / 2 * 0.95 / m_per_px))      # half the block's radius, in pixels
    found = total = 0
    for x, y, nogo in cells:                 # found = red pixels within half a block radius of its centre
        if nogo:
            total += 1
            u, v = apply(Ai, x, y)
            ui, vi = int(round(u)), int(round(v))
            if 0 <= vi < red.shape[0] and 0 <= ui < red.shape[1] and red[max(0, vi - w):vi + w + 1,
                                                                         max(0, ui - w):ui + w + 1].any():
                found += 1
    b_found = 0
    blds = fs.buildings(field, scale)
    for bx_, by_, *_ in blds:
        u, v = apply(Ai, bx_, by_)
        ui, vi = int(round(u)), int(round(v))
        if 0 <= vi < red.shape[0] and 0 <= ui < red.shape[1] and red[max(0, vi - w):vi + w + 1,
                                                                     max(0, ui - w):ui + w + 1].any():
            b_found += 1
    true_x = np.array([e[0][0] for e in edges] + [edges[0][0][0]])
    true_y = np.array([e[0][1] for e in edges] + [edges[0][0][1]])
    gx, gy = np.meshgrid(np.linspace(-15, 15, 300), np.linspace(-15, 15, 300))
    est = hp.points_in_polygon(gx.ravel(), gy.ravel(), inp["fence_x"] * scale + inp["origin"][0],
                               inp["fence_y"] * scale + inp["origin"][1])
    tru = hp.points_in_polygon(gx.ravel(), gy.ravel(), true_x, true_y)
    iou = float((est & tru).sum() / max(1, (est | tru).sum()))
    return {"nogo_blocks_found": found, "nogo_blocks": total, "buildings_found": b_found,
            "buildings": len(blds), "fence_iou": round(iou, 3),
            "metres_per_pixel": round(m_per_px, 4)}


# --------------------------------------------------------------------------- figures

def figures(img, inp, p, scale, out_dir, field, result):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import plot_results as pr
    fig, axes = plt.subplots(1, 3, figsize=(24, 8))
    axes[0].imshow(img)
    axes[0].set_title("1. Overview photo taken before the mission")
    ov = img.copy().astype(float) / 255
    m = inp["masks"]
    ov[m["red"]] = [1, 0.1, 0.1]
    ov[m["blue"]] = [0.1, 0.3, 1]
    for k in ("cyan", "magenta", "yellow"):
        ov[m[k]] = [1, 1, 1]
    axes[1].imshow(ov)
    poly = np.vstack([inp["poly_px"], inp["poly_px"][:1]])
    axes[1].plot(poly[:, 0], poly[:, 1], "-", color="#ffd166", linewidth=2.5)
    axes[1].set_title(f"2. Segmented: {result['check']['nogo_blocks_found']} of {result['check']['nogo_blocks']} "
                      f"no-go blocks found,\nfence overlap {100 * result['check']['fence_iou']:.0f}% with the real fence")
    ax = axes[2]
    g = p["graph"]
    cells = {"x": list(g["all_x"]), "y": list(g["all_y"]), "nogo": [bool(b) for b in g["all_nogo"]]}
    pr.BACKGROUND = None
    hp_size = inp["field_size"]
    pr.hp.field_size = hp_size
    pr.draw_grid(ax, cells, g["placement"]["rotation"], {"x": list(inp["fence_x"]), "y": list(inp["fence_y"])})
    colors = plt.cm.tab20(np.linspace(0, 1, max(2, len(p["flights"]))))
    for f, c in zip(p["flights"], colors):
        r = f["route"]
        ax.plot(g["x"][r], g["y"][r], "-", color=c, linewidth=1.6)
    b = p["base"]
    ax.plot(g["x"][b], g["y"][b], "*", color="black", markersize=16)
    ax.set_title(f"3. Planned on site: {p['count']} hexagons in {len(p['flights'])} flights")
    fig.tight_layout()
    pr.save_panels(fig, os.path.join(out_dir, f"onsite_{field}.png"), names=["photo", "segmentation", "plan"])
    plt.close(fig)


def plot_trajectory(trace, p, inp, scale, out_dir, field):
    """Top view over the planned honeycomb, 3D view, and height over time of the path the drone flew."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import plot_results as pr
    if not trace:
        return
    t = np.array([r[0] for r in trace])
    xyz = np.array([r[1:4] for r in trace], float)
    phase = [r[4] for r in trace]
    hover = np.array([len(r) > 5 and r[5] == 1 for r in trace])
    origin = inp["origin"]
    ux, uy = (xyz[:, 0] - origin[0]) / scale, (xyz[:, 1] - origin[1]) / scale    # field units, as the plan
    names = list(dict.fromkeys(phase))
    flights = [n for n in names if n.startswith("flight")]
    fcol = dict(zip(flights, plt.cm.tab10(np.linspace(0, 1, 10))[:len(flights)] if len(flights) <= 10
                    else plt.cm.tab20(np.linspace(0, 1, len(flights)))))
    color = {"survey": "#7b2cbf", "planning": "#ff006e", "to base": "#555555"} | {n: fcol[n] for n in flights}

    fig = plt.figure(figsize=(18, 8))
    ax = fig.add_subplot(1, 2, 1)
    g = p["graph"]
    cells = {"x": list(g["all_x"]), "y": list(g["all_y"]), "nogo": [bool(b) for b in g["all_nogo"]]}
    pr.BACKGROUND = None
    pr.hp.field_size = inp["field_size"]
    pr.draw_grid(ax, cells, g["placement"]["rotation"], {"x": list(inp["fence_x"]), "y": list(inp["fence_y"])})
    for n in names:
        m = np.array([q == n for q in phase])
        ax.plot(np.where(m, ux, np.nan), np.where(m, uy, np.nan), "-", color=color[n], linewidth=1.4, label=n)
    ax.plot(ux[hover], uy[hover], ".", color="black", markersize=3, label="photo stops")
    ax.plot(ux[0], uy[0], "^", color="black", markersize=10, label="take-off")
    ax.set_xlim(min(0, np.nanmin(ux) - 1), max(inp["field_size"], np.nanmax(ux) + 1))
    ax.set_ylim(min(0, np.nanmin(uy) - 1), max(inp["field_size"], np.nanmax(uy) + 1))
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=8)
    flown = float(np.sum(np.linalg.norm(np.diff(xyz, axis=0), axis=1)))
    ax.set_title(f"Trajectory from above: {flown:.0f} m flown in {t[-1] / 60:.1f} min")

    fig3 = plt.figure(figsize=(10, 8))
    ax3 = fig3.add_subplot(1, 1, 1, projection="3d")
    fx, fy = inp["fence_x"], inp["fence_y"]
    ax3.plot(np.r_[fx, fx[0]] * scale + origin[0], np.r_[fy, fy[0]] * scale + origin[1], 0, "k-", linewidth=1)
    for n in names:
        m = np.array([q == n for q in phase])
        ax3.plot(np.where(m, xyz[:, 0], np.nan), np.where(m, xyz[:, 1], np.nan), np.where(m, xyz[:, 2], np.nan),
                 "-", color=color[n], linewidth=1.2)
    ax3.set_xlabel("x (m)")
    ax3.set_ylabel("y (m)")
    ax3.set_zlabel("height (m)")
    ax3.set_title(f"Trajectory in 3D: highest point {xyz[:, 2].max():.1f} m")
    ax3.view_init(elev=28, azim=-60)
    os.makedirs(os.path.join(out_dir, "charts"), exist_ok=True)
    fig3.savefig(pr.writable_path(os.path.join(out_dir, "charts", f"trajectory_{field}_3_3d.png")), dpi=110,
                 bbox_inches="tight")
    plt.close(fig3)

    ax = fig.add_subplot(1, 2, 2)
    for n in names:
        m = np.array([q == n for q in phase])
        ax.plot(np.where(m, t / 60, np.nan), np.where(m, xyz[:, 2], np.nan), "-", color=color[n], label=n)
    ax.set_xlabel("time (min)")
    ax.set_ylabel("height (m)")
    ax.set_title("Height over time: climb for the photo, hover while planning, then the flights")
    fig.tight_layout()
    pr.save_panels(fig, os.path.join(out_dir, f"trajectory_{field}.png"), names=["top", "height"])
    plt.close(fig)


# --------------------------------------------------------------------------- main

def main():
    global FENCE_CLEARANCE_M, FENCE_HEIGHT_M, SEGMENTER
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", choices=["simulate", "qlabs", "qlabs-shape"], default="simulate")
    ap.add_argument("--field", choices=["test_field", "real_field"], default="test_field",
                    help="which field to build in the scene (the planner never reads its results.json)")
    ap.add_argument("--scale", type=float, default=0.25)
    ap.add_argument("--budget", type=int, default=250, help="grid placements each search may try")
    ap.add_argument("--battery", type=float, default=250.0, help="flight energy one charge allows (field units), as in cases 1-4")
    ap.add_argument("--flights", type=int, default=0, help="fly only the first N flights (0 = all, -1 = none)")
    ap.add_argument("--altitude", type=float, default=1.5)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--hover", type=float, default=1.0)
    ap.add_argument("--camera", choices=["trailing", "overhead", "downward", "front"], default="overhead")
    ap.add_argument("--live", nargs="*", default=[], choices=["downward", "front", "left", "back", "right", "depth"])
    ap.add_argument("--photos", choices=["downward", "front", "none"], default="downward")
    ap.add_argument("--time-scale", type=float, default=1.0, help="qlabs-shape: faster than real time")
    ap.add_argument("--plan-view", choices=["on", "off"], default=None,
                    help="window that shows the plan being made, step by step (on by default in QLabs)")
    ap.add_argument("--live-map", choices=["on", "off"], default=None,
                    help="window with the field from above, drawn while the drone flies (on by default in QLabs)")
    ap.add_argument("--buildings", type=int, default=3, help="buildings placed on free ground inside the field")
    ap.add_argument("--segmenter", choices=["colour", "model"], default="colour",
                    help="find no-go pixels by colour thresholds or with case 19's learned model")
    ap.add_argument("--fence-clearance", type=float, default=FENCE_CLEARANCE_M,
                    help="a hexagon centre closer than this to the fence (m) counts as no-go")
    ap.add_argument("--fence-height", type=float, default=0.6,
                    help="correct the overview photo for a fence this tall (m, 0.6 in the QLabs scene); 0 = off")
    ap.add_argument("--survey", choices=["drone", "camera"], default="drone",
                    help="qlabs: who takes the overview photo, the QDrone 2 climbing above the field or a camera up there")
    a = ap.parse_args()
    fs.BUILDINGS, FENCE_CLEARANCE_M, SEGMENTER = a.buildings, a.fence_clearance, a.segmenter
    FENCE_HEIGHT_M = a.fence_height
    out_dir = os.path.join(HERE, "out", a.backend)
    os.makedirs(out_dir, exist_ok=True)

    qlabs = drone = state = None
    calib = fs.calibration_points(a.field, a.scale)
    survey = "camera" if a.backend != "qlabs" else a.survey
    if a.backend == "simulate":
        img, survey, h = render_overview(a.field, a.scale), "drawn", None
    else:
        from qvl.qlabs import QuanserInteractiveLabs
        qlabs = QuanserInteractiveLabs()
        if not qlabs.open("localhost"):
            raise SystemExit("Could not connect to QLabs. Open QLabs and the QDrone 2 Plane workspace first.")
        qlabs.destroy_all_spawned_actors()
        print(f"placed {fs.build_scene(qlabs, a.field, a.scale, pads=[])} shapes")
        fs.place_calibration(qlabs, a.field, a.scale)
        img = None
        if a.backend == "qlabs":
            edges, _, _ = fs.field_geometry(a.field, a.scale)
            half = max(max(abs(c) for e in edges for p_ in e for c in p_), 2.0)
            takeoff = (0.0, -(half + 2.0))                    # outside the fence, south of the field
            drone = qm.QLabsDrone(camera=a.camera, base=takeoff, qlabs=qlabs, live=a.live,
                                  photo_camera=None if a.photos == "none" else a.photos)
            if survey == "drone":
                img, h, state = drone_overview(drone, a.field, a.scale,
                                               save_dir=os.path.join(out_dir, "survey_test_photos"))
                if img is None:
                    print("the drone could not see the whole field; using the camera above the field instead")
                    survey = "camera"
        if img is None:
            img, h = qlabs_overview(qlabs, a.field, a.scale)
            if drone is not None:
                drone.drone.possess(drone.camera)
        print(f"overview photo taken by the {survey} from {h:.1f} m")
    from PIL import Image
    Image.fromarray(img).save(os.path.join(out_dir, f"overview_{a.field}.png"))

    t0 = time.perf_counter()
    box = {}

    import plan_view
    view = plan_view.PlanView(show=(a.plan_view or ("on" if a.backend != "simulate" else "off")) == "on",
                              save_dir=os.path.join(out_dir, "charts"), prefix=f"{a.field}_")
    PLAN_VIEW.append(view)

    def do_plan():
        try:
            box["inp"] = build_planner_inputs(img, calib, a.scale, camera_alt=h)
            i_ = box["inp"]
            view.field(i_["mask"], i_["fence_x"], i_["fence_y"], i_["field_size"])
            box["p"] = plan(i_["mask"], i_["plan_fence_x"], i_["plan_fence_y"], a.budget, a.battery, view=view,
                            outer_fence=(i_["fence_x"], i_["fence_y"]))
        except Exception as e:
            box["error"] = e

    import threading
    worker = threading.Thread(target=do_plan)
    worker.start()
    if drone is not None and survey == "drone":           # plan while the drone hovers where it took the photo
        print("planning while the drone hovers...")
        state = hold_while(drone, state[0].copy(), worker.is_alive, state)
    else:
        while worker.is_alive():
            view.show()
            time.sleep(0.1)
    worker.join()
    view.show()
    view.close()
    PLAN_VIEW.clear()
    if "error" in box:
        raise box["error"]
    inp, p = box["inp"], box["p"]
    t_plan = time.perf_counter() - t0
    result = {"field": a.field, "backend": a.backend, "survey": survey,
              "survey_altitude_m": round(h, 1) if h else None, "check": check(a.field, a.scale, inp),
              "planning_seconds": round(t_plan, 1), "hexagons": p["count"], "flights": len(p["flights"]),
              "tour_length_m": round(p["tour_length"] * a.scale, 1), "tour_method": p["tour_method"],
              "tours_compared": p["tours_compared"], "flight_method": p["flight_method"],
              "flights_compared": p["compare"],
              "placement": p["graph"]["placement"], "origin_m": [float(c) for c in inp["origin"]]}
    result["fence_clearance"] = fence_clearance(a.field, a.scale, flights_for_drone(p, inp["origin"], a.scale))
    print(json.dumps(result, indent=1))
    figures(img, inp, p, a.scale, out_dir, a.field, result)
    missions = flights_for_drone(p, inp["origin"], a.scale)
    result.update(hex_layers(p, inp["origin"], a.scale))
    with open(os.path.join(out_dir, f"plan_{a.field}.json"), "w") as f:
        json.dump(result | {"missions": missions}, f)

    if a.flights < 0:
        return
    todo = missions[:a.flights] if a.flights else missions
    base = todo[0]["points"][0][:2]
    if (a.live_map or ("on" if a.backend != "simulate" else "off")) == "on":
        import live_map as lm
        hexes = {n: q[:2] for fl in todo for n, q in zip(fl["nodes"], fl["points"]) if q[2]}
        LIVE_MAP.append(lm.LiveMap(a.field, a.scale, hexes, p["graph"]["placement"]["rotation"],
                                   title="Live map", nogo=result["nogo_m"], skipped=result["skipped_m"]))
    if a.backend == "qlabs":
        state = goto(drone, [base[0], base[1], a.altitude], state=state,       # from the photo spot to the base
                     phase="to base")
    elif a.backend == "qlabs-shape":
        drone = qm.QLabsShapeDrone(base=base, qlabs=qlabs)
        drone.time_scale = a.time_scale
    else:
        drone = qm.KinematicDrone()
    flown = []
    for i, fl in enumerate(todo, start=1):
        photo_dir = os.path.join(out_dir, "photos", a.field, f"flight_{i:02d}") \
            if a.backend == "qlabs" and a.photos != "none" else None
        in_air = a.backend == "qlabs" and i == 1                 # the first flight starts from the hover
        on_step = None
        if LIVE_MAP:
            def on_step(pos, t, pilot, fl=fl, i=i, t0=(TRACE[-1][0] if TRACE else 0.0)):
                if pilot.hovering:
                    k_ = pilot.point_index[pilot.i] if pilot.i < len(pilot.point_index) else None
                    if k_ is not None and fl["points"][k_][2]:
                        LIVE_MAP[0].photographed(fl["nodes"][k_], 0)
                LIVE_MAP[0].update([pos], [f"flight {i} of {len(todo)}"], t0 + t)
        res = qm.fly(drone, fl, a.altitude, a.speed, a.hover, 0.05, photo_dir=photo_dir, start=not in_air,
                     on_step=on_step)
        t0 = TRACE[-1][0] if TRACE else 0.0
        _T0.clear()                                              # wall clock restarts after the flight
        for row in res["log"]:
            TRACE.append([round(t0 + row[0], 2), row[1], row[2], row[3], f"flight {i}", row[5]])
        flown.append({k: res[k] for k in ("completed", "time_s", "flown_m", "collisions", "stops_made", "photos")})
        print(f"flight {i}: {fl['stops']} stops, {res['time_s']:.0f} s, collisions {res['collisions']}, "
              f"photos {res['photos']}, {'done' if res['completed'] else 'NOT completed'}")
    with open(os.path.join(out_dir, f"flown_{a.field}.json"), "w") as f:
        json.dump(flown, f, indent=1)
    with open(os.path.join(out_dir, f"trajectory_{a.field}.json"), "w") as f:
        json.dump(TRACE, f)
    if LIVE_MAP:
        LIVE_MAP[0].save(os.path.join(out_dir, "charts", f"live_map_{a.field}.png"))
        LIVE_MAP[0].close()
    try:
        plot_trajectory(TRACE, p, inp, a.scale, out_dir, a.field)
        folder = os.path.join(out_dir, "charts")
        print(f"trajectory charts saved in {folder}")
        if a.backend != "simulate" and sys.platform == "win32":
            os.startfile(os.path.join(folder, f"trajectory_{a.field}_1_top.png"))    # open the top view
    except Exception as e:                                        # a chart must never stop the run
        print(f"could not draw the trajectory: {e}")
    if qlabs is not None:
        if hasattr(drone, "close_live"):
            drone.close_live()
        qlabs.close()


if __name__ == "__main__":
    main()
