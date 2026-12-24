"""
Builds the field inside a QLabs scene with Quanser's basic shapes, made to look like a small farm:
  - the fence as a wooden fence: posts every half metre, a wide top rail and a thin middle rail
  - no-go hexagons as raised red blocks (round, inscribed in the hexagon), lower than the fence
  - outside the field, beyond the calibration squares: a barn, hay bales, a pond, a dirt track and trees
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
                decor=True):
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
    for x, y, nogo in cells:
        if nogo:
            shape("cylinder", [x, y, block_height / 2], [0, 0, 0], [2 * inner, 2 * inner, block_height],
                  [0.85, 0.15, 0.15], True)
        elif free_markers:
            shape("cylinder", [x, y, 0.005], [0, 0, 0], [0.5 * inner, 0.5 * inner, 0.01], [0.2, 0.7, 0.45], False)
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
