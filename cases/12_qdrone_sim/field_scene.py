"""
Builds the field inside a QLabs scene with Quanser's basic shapes:
  - the fence as low blue walls along every fence edge (blue so a camera above can tell them from shadows)
  - no-go hexagons as raised red blocks (round, inscribed in the hexagon)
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


def build_scene(qlabs, field, scale, pads=(), free_markers=False, wall_height=0.25, block_height=0.3, first_id=0):
    """Spawns the field into an open QLabs connection. Returns how many shapes were placed."""
    from qvl.basic_shape import QLabsBasicShape

    edges, cells, r = field_geometry(field, scale)
    n = first_id

    def shape(kind, loc, rot, size, color, collide):
        nonlocal n
        s = QLabsBasicShape(qlabs)
        n += 1
        s.spawn_id(actorNumber=n, location=loc, rotation=rot, scale=size, configuration=kind,
                   waitForConfirmation=False)
        s.set_material_properties(color=color, roughness=0.8, metallic=False, waitForConfirmation=False)
        s.set_enable_collisions(collide, waitForConfirmation=False)

    for (x0, y0), (x1, y1) in edges:                                   # fence walls
        length = math.dist((x0, y0), (x1, y1))
        shape(QLabsBasicShape.SHAPE_CUBE, [(x0 + x1) / 2, (y0 + y1) / 2, wall_height / 2],
              [0, 0, math.atan2(y1 - y0, x1 - x0)], [length, 0.08, wall_height], [0.1, 0.25, 0.85], True)
    inner = r * math.sqrt(3) / 2 * 0.95                                  # disc inside each hexagon
    for x, y, nogo in cells:
        if nogo:
            shape(QLabsBasicShape.SHAPE_CYLINDER, [x, y, block_height / 2], [0, 0, 0],
                  [2 * inner, 2 * inner, block_height], [0.85, 0.15, 0.15], True)
        elif free_markers:
            shape(QLabsBasicShape.SHAPE_CYLINDER, [x, y, 0.005], [0, 0, 0],
                  [0.5 * inner, 0.5 * inner, 0.01], [0.2, 0.7, 0.45], False)
    for x, y in pads:                                                    # base and landing pads
        shape(QLabsBasicShape.SHAPE_CYLINDER, [x, y, 0.005], [0, 0, 0], [0.6, 0.6, 0.01], [0.1, 0.1, 0.12], False)
    return n - first_id


CALIBRATION = {"green": [0.1, 0.8, 0.1], "magenta": [0.85, 0.1, 0.8], "yellow": [0.95, 0.85, 0.05]}


def calibration_points(field, scale):
    """Three coloured squares just outside the field at known places, so a photo from above can be
    turned into metres: green on +x, magenta on +y, yellow at (-x, -y)."""
    edges, _, _ = field_geometry(field, scale)
    half = max(max(abs(c) for e in edges for p in e for c in p), 2.0)
    a = half + 1.0
    return {"green": (a, 0.0), "magenta": (0.0, a), "yellow": (-a, -a)}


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
