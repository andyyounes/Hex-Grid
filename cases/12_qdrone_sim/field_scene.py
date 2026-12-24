"""
Builds the field inside a QLabs scene with Quanser's basic shapes, made to look like a small farm:
  - the fence as a wooden fence: posts every half metre, a wide top rail and a thin middle rail
  - no-go hexagons as trees (round trees and pines of different sizes, below the drones' flying height),
    and the big connected no-go patches (5 hexagons or more) as lakes,
    or with nogo="blocks" as raised red blocks (round, inscribed in the hexagon), lower than the fence
  - a pale grass meadow under the field (free ground, not no-go)
  - buildings (houses and sheds with red roofs) on free ground inside the field, which the planner has to
    find in the photo and avoid (how many: BUILDINGS, set by --buildings)
  - a gravel track across the field (grey, the drone may fly over it and photograph it)
  - outside the field, beyond the calibration squares: an asphalt road, a barn, hay bales, a pond, a dirt
    track, trees and mountains in the distance
  - free hexagon centres as flat green discs (optional, they are many)
  - the base and one landing pad per drone as flat dark discs

The field image can't be laid on the ground through the Python API, so these shapes stand in for it.
Coordinates are metres, centred on the middle of the field, z up, as in qdrone_missions.py.
"""
import json
import math
import os

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CASES = {"test_field": "01_test_field", "real_field": "02_real_field"}


def field_geometry(field, scale):
    """Fence edges, hexagon centres and the hexagon radius, in metres."""
    with open(os.path.join(ROOT, "cases", CASES[field], "results.json")) as f:
        d = json.load(f)
    size = d["params"]["field_size"]
    to_m = lambda px, py: ((px - size / 2) * scale, (py - size / 2) * scale)
    fx, fy = d["fence"]["x"], d["fence"]["y"]
    pts = [to_m(x, y) for x, y in zip(fx, fy)]
    if pts[0] != pts[-1]:
        pts.append(pts[0])
    edges = [(a, b) for a, b in zip(pts, pts[1:]) if math.dist(a, b) > 1e-6]
    cells = [(*to_m(x, y), bool(n)) for x, y, n in zip(d["cells"]["x"], d["cells"]["y"], d["cells"]["nogo"])]
    return edges, cells, d["params"]["radius"] * scale


WOOD = [0.42, 0.26, 0.11]
WATER = [0.1, 0.22, 0.8]          # deep blue: QLabs light shifts it towards cyan, so keep it far from the cyan square
GRASS = [0.58, 0.68, 0.45]          # pale sage: far less saturated than the trees, so it stays free


BUILDINGS = 3       # buildings placed on free ground inside the field (set by the case scripts' --buildings)
ROOF = [0.72, 0.13, 0.1]


def buildings(field, scale, n=None, seed=11, keep_clear=((0.0, 0.0),), clear_m=2.5):
    """n buildings on free ground inside the field, away from the fence and from the take-off area.
    Returns (x, y, length, width, yaw) in metres; the same n and seed always give the same buildings."""
    import numpy as np
    n = BUILDINGS if n is None else n
    if n <= 0:
        return []
    edges, cells, r = field_geometry(field, scale)
    fence = [e[0] for e in edges]

    def inside(px, py):
        c = False
        for (x0, y0), (x1, y1) in zip(fence, fence[1:] + fence[:1]):
            if (y0 > py) != (y1 > py) and px < x0 + (py - y0) * (x1 - x0) / (y1 - y0):
                c = not c
        return c

    def to_fence(px, py):
        best = 1e9
        for (x0, y0), (x1, y1) in edges:
            dx, dy = x1 - x0, y1 - y0
            t = max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / max(1e-9, dx * dx + dy * dy)))
            best = min(best, math.hypot(px - x0 - t * dx, py - y0 - t * dy))
        return best

    nogo = [(x, y) for x, y, g in cells if g]
    free = [(x, y) for x, y, g in cells if not g and inside(x, y) and to_fence(x, y) > 1.2
            and all(math.dist((x, y), k) > clear_m for k in keep_clear)
            and all(math.dist((x, y), q) > 1.5 * r for q in nogo)]
    rng = np.random.default_rng(seed)
    out = []
    for i in rng.permutation(len(free)):
        x, y = free[i]
        if all(math.dist((x, y), (b[0], b[1])) > 2.5 for b in out):
            big = len(out) % 2 == 0
            out.append((x, y, 0.9 if big else 0.6, 0.6 if big else 0.45, float(rng.uniform(0, math.pi))))
        if len(out) == n:
            break
    return out


def lake_cells(cells, r, min_size=5):
    """No-go hexagons in connected patches of at least min_size become a lake; the rest become trees."""
    nogo = [(x, y) for x, y, n in cells if n]
    seen, lake = set(), set()
    for i in range(len(nogo)):
        if i in seen:
            continue
        group, stack = [], [i]
        seen.add(i)
        while stack:
            j = stack.pop()
            group.append(j)
            for k in range(len(nogo)):
                if k not in seen and math.dist(nogo[j], nogo[k]) < 1.1 * math.sqrt(3) * r:
                    seen.add(k)
                    stack.append(k)
        if len(group) >= min_size:
            lake.update(nogo[j] for j in group)
    return lake
def clear_pads(field, scale, pads, gap=0.4, spacing=1.2, wall=0.6):
    """Moves each landing pad, if needed, to the nearest spot that is clear of trees, lakes and buildings,
    inside the fence and at least `spacing` m from the other pads, so no drone starts inside a tree."""
    edges, cells, r = field_geometry(field, scale)
    fence = [e[0] for e in edges]
    lake = lake_cells(cells, r)
    blocked = [(x, y, (1.05 if (x, y) in lake else 0.9) * r + gap) for x, y, g in cells if g]
    blocked += [(bx, by, math.hypot(bl, bw) / 2 + 0.05 + gap) for bx, by, bl, bw, _ in buildings(field, scale)]

    def inside(px, py):
        c = False
        for (x0, y0), (x1, y1) in zip(fence, fence[1:] + fence[:1]):
            if (y0 > py) != (y1 > py) and px < x0 + (py - y0) * (x1 - x0) / (y1 - y0):
                c = not c
        return c

    def to_fence(px, py):
        best = 1e9
        for (x0, y0), (x1, y1) in edges:
            dx, dy = x1 - x0, y1 - y0
            t = max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / max(1e-9, dx * dx + dy * dy)))
            best = min(best, math.hypot(px - x0 - t * dx, py - y0 - t * dy))
        return best

    out = []

    def ok(px, py):
        return (inside(px, py) and to_fence(px, py) > wall and all(math.hypot(px - x, py - y) > d for x, y, d in blocked)
                and all(math.hypot(px - x, py - y) >= spacing for x, y in out))

    for px, py in pads:
        spot = (px, py) if ok(px, py) else None
        rad = 0.1
        while spot is None and rad < 6.0:
            for k in range(36):
                q = (px + rad * math.cos(k * math.pi / 18), py + rad * math.sin(k * math.pi / 18))
                if ok(*q):
                    spot = q
                    break
            rad += 0.1
        out.append(spot if spot else (px, py))
    return [(round(x, 3), round(y, 3)) for x, y in out]


GREENS = [[0.13, 0.42, 0.13], [0.2, 0.52, 0.16], [0.09, 0.35, 0.12], [0.24, 0.47, 0.1]]


def tree_shapes(x, y, size, rng, top=1.1):
    """A round tree or a pine filling a disc of the given diameter; returns (kind, location, scale, colour)."""
    trunk_h = 0.3
    out = [("cylinder", [x, y, trunk_h / 2], [0.07, 0.07, trunk_h], [0.35, 0.22, 0.1])]
    green = GREENS[int(rng.integers(len(GREENS)))]
    if rng.random() < 0.3:                                             # pine
        h = min(top - trunk_h + 0.15, size * rng.uniform(1.0, 1.3))
        out.append(("cone", [x, y, trunk_h - 0.15 + h / 2], [size, size, h], green))
    else:                                                              # round tree, slightly squashed
        h = min(top - trunk_h, size * 0.85)
        out.append(("sphere", [x, y, trunk_h + h / 2], [size, size, h], green))
    return out


def build_scene(qlabs, field, scale, pads=(), free_markers=False, wall_height=0.6, block_height=0.3, first_id=0,
                decor=True, nogo="trees"):
    """Spawns the field into an open QLabs connection. Returns how many shapes were placed."""
    import numpy as np
    from qvl.basic_shape import QLabsBasicShape

    edges, cells, r = field_geometry(field, scale)
    n = first_id
    kinds = {"cube": QLabsBasicShape.SHAPE_CUBE, "cylinder": QLabsBasicShape.SHAPE_CYLINDER,
             "sphere": QLabsBasicShape.SHAPE_SPHERE, "cone": QLabsBasicShape.SHAPE_CONE}

    def shape(kind, loc, rot, size, color, collide):
        nonlocal n
        s = QLabsBasicShape(qlabs)
        n += 1
        s.spawn_id(actorNumber=n, location=loc, rotation=rot, scale=size, configuration=kinds[kind],
                   waitForConfirmation=False)
        s.set_material_properties(color=color, roughness=0.85, metallic=False, waitForConfirmation=False)
        s.set_enable_collisions(collide, waitForConfirmation=False)

    if decor:                                                          # meadow: pale grass, free to fly over
        a = max(max(abs(c) for e in edges for p in e for c in p), 2.0) + 1.0
        shape("cube", [0.0, 0.0, 0.002], [0, 0, 0], [2 * a + 3, 2 * a + 3, 0.004], GRASS, False)
    for (x0, y0), (x1, y1) in edges:                                   # wooden fence
        length = math.dist((x0, y0), (x1, y1))
        yaw = math.atan2(y1 - y0, x1 - x0)
        mx, my = (x0 + x1) / 2, (y0 + y1) / 2
        shape("cube", [mx, my, wall_height - 0.02], [0, 0, yaw], [length + 0.06, 0.1, 0.04], WOOD, True)
        shape("cube", [mx, my, wall_height * 0.6], [0, 0, yaw], [length, 0.04, 0.05], WOOD, True)
        shape("cube", [mx, my, wall_height * 0.25], [0, 0, yaw], [length, 0.04, 0.05], WOOD, True)
        posts = max(1, int(length / 0.5))
        for k in range(posts):
            t = k / posts
            shape("cylinder", [x0 + t * (x1 - x0), y0 + t * (y1 - y0), wall_height / 2], [0, 0, 0],
                  [0.07, 0.07, wall_height], WOOD, True)
    rng = np.random.default_rng(7)
    inner = r * math.sqrt(3) / 2 * 0.95                                  # disc inside each hexagon
    lake = lake_cells(cells, r) if nogo == "trees" else set()
    for x, y, is_nogo in cells:
        if (x, y) in lake:                                               # water, a little wider than the hexagon
            shape("cylinder", [x, y, 0.012], [0, 0, 0], [2.1 * r, 2.1 * r, 0.02], WATER, False)
        elif is_nogo and nogo == "trees":
            for kind, loc, size, col in tree_shapes(x, y, 2 * inner * rng.uniform(0.82, 1.0), rng):
                shape(kind, loc, [0, 0, 0], size, col, True)
        elif is_nogo:
            shape("cylinder", [x, y, block_height / 2], [0, 0, 0], [2 * inner, 2 * inner, block_height],
                  [0.85, 0.15, 0.15], True)
        elif free_markers and not is_nogo:
            shape("cylinder", [x, y, 0.005], [0, 0, 0], [0.5 * inner, 0.5 * inner, 0.01], [0.2, 0.7, 0.45], False)
    if decor:                                                            # gravel track across the field
        xs = [c for e in edges for p in e for c in p[:1]]
        ys = [c for e in edges for p in e for c in p[1:]]
        cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
        span = max(max(xs) - min(xs), max(ys) - min(ys))
        shape("cube", [cx, cy - 0.15 * span, 0.004], [0, 0, 0.45], [1.15 * span, 0.35, 0.008], [0.62, 0.62, 0.6],
              False)
    for bx_, by_, bl, bw, byaw in buildings(field, scale):              # houses and sheds, red roofs
        shape("cube", [bx_, by_, 0.25], [0, 0, byaw], [bl, bw, 0.5], [0.85, 0.82, 0.75], True)
        shape("cube", [bx_, by_, 0.54], [0, 0, byaw], [bl + 0.1, bw + 0.1, 0.08], ROOF, True)
    for x, y in pads:                                                    # base and landing pads
        shape("cylinder", [x, y, 0.005], [0, 0, 0], [0.6, 0.6, 0.01], [0.1, 0.1, 0.12], False)
    if decor:                                                            # outside the calibration squares
        a = max(max(abs(c) for e in edges for p in e for c in p), 2.0) + 1.0
        bx, by = a + 2.2, a * 0.4
        shape("cube", [bx, by, 0.35], [0, 0, 0.3], [1.4, 1.0, 0.7], [0.62, 0.12, 0.1], True)      # barn
        shape("cube", [bx, by, 0.75], [0, 0, 0.3], [1.55, 1.15, 0.12], [0.25, 0.22, 0.2], True)   # roof
        shape("cube", [bx - 0.55, by - 0.3, 0.2], [0, 0, 0.3], [0.05, 0.4, 0.4], [0.9, 0.9, 0.85], False)
        for k in range(3):                                                                         # hay bales
            shape("cylinder", [bx - 1.2 + 0.45 * k, by - 1.2, 0.18], [math.pi / 2, 0, 0.3], [0.36, 0.36, 0.45],
                  [0.85, 0.72, 0.38], True)
        px_, py_ = -a - 2.0, a * 0.3                                                                # pond
        shape("cylinder", [px_, py_, 0.01], [0, 0, 0], [2.2, 1.5, 0.02], [0.2, 0.45, 0.75], False)
        for k in range(5):                                                                         # reeds
            ang = 2 * math.pi * k / 5
            shape("cone", [px_ + 1.15 * math.cos(ang), py_ + 0.8 * math.sin(ang), 0.15], [0, 0, 0],
                  [0.12, 0.12, 0.3], [0.35, 0.5, 0.2], False)
        shape("cube", [0.0, -a - 1.6, 0.006], [0, 0, 0], [0.9, 2.2, 0.012], [0.55, 0.42, 0.28], False)  # track
        ry = -a - 3.2                                                                              # asphalt road
        shape("cube", [0.0, ry, 0.006], [0, 0, 0], [4 * a + 12, 1.4, 0.012], [0.18, 0.18, 0.2], False)
        for k in range(-int(2 * a + 5), int(2 * a + 6), 2):
            shape("cube", [float(k), ry, 0.013], [0, 0, 0], [0.9, 0.08, 0.004], [0.95, 0.95, 0.9], False)
        for k, (ang, dist, h) in enumerate([(1.9, 11, 5.0), (2.4, 13, 6.5), (2.9, 12, 4.5), (0.9, 14, 6.0),
                                             (0.4, 12, 4.0), (3.6, 13, 5.5)]):                         # mountains
            mx, my = (a + dist) * math.cos(ang), (a + dist) * math.sin(ang)
            shape("cone", [mx, my, h / 2], [0, 0, 0], [h * 1.6, h * 1.6, h], [0.4, 0.37, 0.33], True)
            shape("cone", [mx, my, h * 0.85], [0, 0, 0], [h * 0.48, h * 0.48, h * 0.3], [0.95, 0.95, 0.97], False)
        for k in range(14):                                                                        # trees
            ang = 2 * math.pi * k / 14 + 0.4
            rad = a + 1.6 + 0.9 * rng.random()
            tx, ty = rad * math.cos(ang), rad * math.sin(ang)
            if math.dist((tx, ty), (bx, by)) < 2.0 or math.dist((tx, ty), (px_, py_)) < 1.8 \
                    or (abs(tx) < 0.9 and ty < -a):
                continue
            for kind, loc, size, col in tree_shapes(tx, ty, rng.uniform(0.6, 1.0), rng, top=1.6):
                shape(kind, loc, [0, 0, 0], size, col, True)
    return n - first_id


CALIBRATION = {"cyan": [0.05, 0.8, 0.85], "magenta": [0.85, 0.1, 0.8], "yellow": [0.95, 0.85, 0.05]}


def calibration_points(field, scale):
    """Three coloured squares just outside the field at known places, so a photo from above can be
    turned into metres: cyan on +x, magenta on +y, yellow at (-x, -y). (Not green: the trees are green.)"""
    edges, _, _ = field_geometry(field, scale)
    half = max(max(abs(c) for e in edges for p in e for c in p), 2.0)
    a = half + 1.0
    return {"cyan": (a, 0.0), "magenta": (0.0, a), "yellow": (-a, -a)}


def place_calibration(qlabs, field, scale, first_id=5000, size=0.5):
    from qvl.basic_shape import QLabsBasicShape
    pts = calibration_points(field, scale)
    for k, (name, (x, y)) in enumerate(pts.items()):
        s = QLabsBasicShape(qlabs)
        s.spawn_id(actorNumber=first_id + k, location=[x, y, 0.005], rotation=[0, 0, 0], scale=[size, size, 0.01],
                   configuration=QLabsBasicShape.SHAPE_CUBE, waitForConfirmation=True)
        s.set_material_properties(color=CALIBRATION[name], roughness=0.9, metallic=False, waitForConfirmation=False)
        s.set_enable_collisions(False, waitForConfirmation=False)
    return pts
