"""
Hexagon grid path planning for agriculture.

A field is covered by a hexagon grid. The centre of every hexagon is a waypoint.
No-go zones (vegetation, buildings) come from a segmentation of the field and
are removed from the waypoint graph. On what is left we compare path planning
methods:

  * Dijkstra, A* and D* Lite for a route from a start waypoint to a goal waypoint
    (D* Lite also repairs its route when a new no-go zone appears mid-mission)
  * a coverage tour that visits every free waypoint inside the fence
    (nearest neighbour, then 2-opt), with every leg routed around no-go zones

This is the continuation of Test_13(TSP).py (Hex-Grid repo). The grid generation,
the fence shape and the nearest-neighbour idea are kept from that file; the bugs
listed in README.md are fixed.

Needs only numpy and Pillow:  pip install numpy pillow
Run:                          python hex_path_planning.py
Use your own segmentation:    python hex_path_planning.py --mask my_mask.png
                              (white = no-go, black = free; it is stretched over the field)
"""

import argparse
import heapq
import json
import time

import numpy as np
from PIL import Image

# Definitions (same names and values as Test_13)
radius = 2
hexagon_twist_angle = 60
grid_twist_angle = 60
gap_factor = 0.999

# Field size in metres-like units and pixels per unit of the field image
field_size = 60
pixels_per_unit = 10

# A cell is a no-go cell if at least this share of it is no-go in the mask
nogo_cell_fraction = 0.3



# Function to rotate points
def rotate_points(x, y, angle):
    rotated_x = x * np.cos(angle) - y * np.sin(angle)
    rotated_y = x * np.sin(angle) + y * np.cos(angle)
    return rotated_x, rotated_y


def distance_between_points(x1, y1, x2, y2):
    """Euclidean distance. (Test_13 had *2 instead of **2 here.)"""
    return np.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2)


# ---------------------------------------------------------------------------
# 1. Hexagon grid
# ---------------------------------------------------------------------------

def generate_honeycomb_centers(range_val, extra_rotation=0.0):
    """Honeycomb centres exactly as in Test_13, then both twists (plus an optional extra twist in degrees)."""
    center_x = []
    center_y = []
    for i in range(-range_val, range_val + 1):
        for j in range(-range_val, range_val + 1):
            cx = (3 * radius * j) - (j) * 1.5 * radius
            cy = np.sqrt(3) * radius * i + (j % 2) * np.sqrt(3) * radius / 2
            center_x.append(cx)
            center_y.append(cy)
    center_x = np.array(center_x)
    center_y = np.array(center_y)

    hexagon_twist_angle_rad = np.deg2rad(hexagon_twist_angle)
    grid_twist_angle_rad = np.deg2rad(grid_twist_angle + extra_rotation)
    rotated_center_x, rotated_center_y = rotate_points(center_x, center_y, hexagon_twist_angle_rad)
    # Both twists. Test_13 planned its tour on rotated_center_x (one twist) but
    # drew grid_center_x (two twists), so the tour was on different points.
    grid_center_x, grid_center_y = rotate_points(rotated_center_x, rotated_center_y, grid_twist_angle_rad)
    return grid_center_x, grid_center_y


def hexagon_vertices(cx, cy, scale=1.0, rotation=0.0):
    t = np.linspace(0, 2 * np.pi, 7)[:-1] + np.deg2rad(rotation)
    return cx + scale * radius * np.cos(t), cy + scale * radius * np.sin(t)


# ---------------------------------------------------------------------------
# 2. Fence
# ---------------------------------------------------------------------------

def points_in_polygon(px, py, poly_x, poly_y):
    """Ray casting point-in-polygon (replaces matplotlib Path so numpy is enough)."""
    px = np.asarray(px, dtype=float)
    py = np.asarray(py, dtype=float)
    inside = np.zeros(px.shape, dtype=bool)
    n = len(poly_x)
    j = n - 1
    for i in range(n):
        xi, yi, xj, yj = poly_x[i], poly_y[i], poly_x[j], poly_y[j]
        crosses = ((yi > py) != (yj > py)) & (px < (xj - xi) * (py - yi) / (yj - yi + 1e-12) + xi)
        inside ^= crosses
        j = i
    return inside


# ---------------------------------------------------------------------------
# 3. Field and segmentation of no-go zones
# ---------------------------------------------------------------------------

# Outline of the drone photo in my segmentation heatmap, as fractions of its width and height
REFERENCE_OUTLINE = [(0.05, 0.89), (0.13, 0.97), (0.40, 0.99), (0.93, 0.99), (0.97, 0.75), (1.0, 0.45),
                     (0.98, 0.06), (0.86, 0.03), (0.15, 0.02), (0.0, 0.25), (0.0, 0.80)]


def box_blur(a, k):
    """Mean filter with a (2k+1) x (2k+1) window, using cumulative sums."""
    p = np.pad(a.astype(float), k + 1, mode="edge")
    c = p.cumsum(0).cumsum(1)
    w = 2 * k + 1
    out = c[w:, w:] - c[:-w, w:] - c[w:, :-w] + c[:-w, :-w]
    return out[:a.shape[0], :a.shape[1]] / (w * w)


def make_reference_field(seed=7):
    """
    Test field modelled on my drone photo: an irregular photo outline, dusty soil, dirt
    roads (two joining from the left, one long diagonal at the bottom, one at the top),
    shrubs scattered along the roads, a large vegetation patch on the right and a building.
    Returns the RGB image, the photo footprint mask and the outline (fence) in field units.
    """
    rng = np.random.default_rng(seed)
    n = field_size * pixels_per_unit
    ys, xs = np.mgrid[0:n, 0:n] / pixels_per_unit
    yw = field_size - ys
    W = float(field_size)
    H = W * 1076 / 1280                                # same aspect as the photo
    y0 = (W - H) / 2
    fx = np.array([p[0] * W for p in REFERENCE_OUTLINE] + [REFERENCE_OUTLINE[0][0] * W])
    fy = np.array([y0 + p[1] * H for p in REFERENCE_OUTLINE] + [y0 + REFERENCE_OUTLINE[0][1] * H])
    valid = points_in_polygon(xs.ravel(), yw.ravel(), fx, fy).reshape(n, n)

    # soil: purple-grey dust with slow and fast variation
    slow = box_blur(rng.normal(0, 1, (n, n)), 25)
    slow = slow / (np.abs(slow).max() + 1e-9)
    img = np.empty((n, n, 3))
    img[..., 0] = 150 + 18 * slow
    img[..., 1] = 140 + 14 * slow
    img[..., 2] = 152 + 10 * slow
    img += rng.normal(0, 7, img.shape)

    # roads: y as a function of x (field units), width ~1.3
    def band(fn, x_from, x_to, width=1.3):
        yy = fn(xs)
        return (np.abs(yw - yy) < width / 2) & (xs >= x_from) & (xs <= x_to)
    road_a = lambda x: y0 + H * (0.62 - 0.03 * np.sin(x / W * 3.0))
    road_b = lambda x: y0 + H * (0.44 + 0.20 * (x / W) ** 1.3)
    road_c = lambda x: y0 + H * (0.08 + 0.36 * (x / W) - 0.05 * np.sin(x / W * 4))
    road_d = lambda x: y0 + H * (0.90 + 0.03 * (x / W))
    roads = (band(road_a, 0, W) | band(road_b, 0, 0.58 * W) | band(road_c, 0.03 * W, W)
             | band(road_d, 0.30 * W, 0.72 * W))
    img[roads] = img[roads] * 0.3 + np.array([205, 196, 184]) * 0.7

    # shrubs: small blobs, more of them next to the roads
    veg = np.zeros((n, n), dtype=bool)

    def blob(cx, cy, r, wob=0.25):
        ang = np.arctan2(yw - cy, xs - cx)
        rr = r * (1 + wob * np.sin(3 * ang + rng.random() * 6) + 0.5 * wob * np.sin(5 * ang + rng.random() * 6))
        return (xs - cx) ** 2 + (yw - cy) ** 2 < rr ** 2

    for fn, x_from, x_to in ((road_a, 0, W), (road_b, 0, 0.58 * W), (road_c, 0.03 * W, W), (road_d, 0.3 * W, 0.72 * W)):
        for _ in range(9):
            cx = rng.uniform(x_from, x_to)
            side = rng.choice([-1, 1])
            veg |= blob(cx, fn(cx) + side * rng.uniform(1.3, 3.0), rng.uniform(0.5, 1.4))
    for _ in range(26):                                 # scattered elsewhere
        veg |= blob(rng.uniform(2, W - 2), rng.uniform(y0 + 2, y0 + H - 2), rng.uniform(0.4, 1.1))
    for _ in range(22):                                 # large patch, upper right
        veg |= blob(0.80 * W + rng.normal(0, 4.5), y0 + 0.70 * H + rng.normal(0, 2.2), rng.uniform(1.0, 2.4))
    for _ in range(8):                                  # cluster, lower right
        veg |= blob(0.78 * W + rng.normal(0, 2.5), y0 + 0.17 * H + rng.normal(0, 1.5), rng.uniform(0.6, 1.2))
    shade = rng.normal(0, 10, (n, n))
    img[veg] = np.stack([70 + shade[veg], 105 + shade[veg], 55 + shade[veg] * 0.5], axis=1)

    # building with a red-brown roof and its shadow
    bx, by = 0.55 * W, y0 + 0.47 * H
    roof = (np.abs(xs - bx) < 1.6) & (np.abs(yw - by) < 1.0)
    shadow = (np.abs(xs - bx - 0.6) < 1.6) & (np.abs(yw - by + 0.6) < 1.0) & ~roof
    img[shadow] = img[shadow] * 0.45
    img[roof] = np.array([165, 75, 60])

    img[~valid] = np.array([10, 15, 60])                # dark border around the photo
    return np.clip(img, 0, 255).astype(np.uint8), valid, (fx, fy)


def segment_field(img, valid):
    """
    Segmentation of the reference field from its colours.
      vegetation : excess green index ExG = 2g - r - b (chromatic coordinates) above 0.08
      building   : red clearly above green and blue
      roads      : bright, low-saturation pixels (soft cost, not blocked)
    Returns (no_go, vegetation, building, roads).
    """
    rgb = img.astype(float)
    total = rgb.sum(axis=2) + 1e-9
    r, g, b = rgb[..., 0] / total, rgb[..., 1] / total, rgb[..., 2] / total
    exg = 2 * g - r - b
    vegetation = (exg > 0.08) & valid
    building = (rgb[..., 0] > rgb[..., 1] + 50) & (rgb[..., 0] > rgb[..., 2] + 50) & valid
    bright = rgb.mean(axis=2)
    spread = rgb.max(axis=2) - rgb.min(axis=2)
    roads = (bright > 180) & (spread < 35) & valid
    return vegetation | building | ~valid, vegetation, building, roads


def risk_from_field(vegetation, building, roads):
    """Soft cost for the reference field: roads (vehicles) and the ground right next to shrubs."""
    near = box_blur((vegetation | building).astype(float), 2 * pixels_per_unit // 2)
    risk = np.maximum(0.5 * roads, np.clip(near * 3, 0, 1) * 0.6)
    risk[vegetation | building] = 1.0
    return risk


def load_mask(path):
    n = field_size * pixels_per_unit
    m = Image.open(path).convert("L").resize((n, n), Image.NEAREST)
    return np.array(m) > 127


def remove_overlay_lines(img, passes=4):
    """
    Removes thin white lines drawn over the image (e.g. an old hexagon overlay):
    white pixels are filled from their non-white neighbours, a few pixels at a time.
    """
    rgb = np.array(img.convert("RGB")).astype(float)
    hsv = np.array(img.convert("HSV")).astype(float) / 255.0
    white = (hsv[..., 1] < 0.25) & (hsv[..., 2] > 0.7)
    for _ in range(passes):
        if not white.any():
            break
        total = np.zeros_like(rgb)
        count = np.zeros(white.shape)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                shifted = np.roll(np.roll(rgb, dy, 0), dx, 1)
                ok = ~np.roll(np.roll(white, dy, 0), dx, 1)
                total += shifted * ok[..., None]
                count += ok
        fill = white & (count > 0)
        rgb[fill] = total[fill] / count[fill][:, None]
        white &= ~fill
    return Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8))


def flood_from_border(m):
    """Pixels of m connected (4-neighbour) to the image border."""
    reach = np.zeros_like(m)
    reach[0, :], reach[-1, :], reach[:, 0], reach[:, -1] = m[0, :], m[-1, :], m[:, 0], m[:, -1]
    while True:
        grow = reach.copy()
        grow[1:, :] |= reach[:-1, :]
        grow[:-1, :] |= reach[1:, :]
        grow[:, 1:] |= reach[:, :-1]
        grow[:, :-1] |= reach[:, 1:]
        grow &= m
        if (grow == reach).all():
            return reach
        reach = grow


def mask_from_heatmap(path, red_hue=75, min_saturation=0.38, min_value=0.3, clean_path=None):
    """
    Reads a segmentation heatmap (jet colours: red, orange and yellow = no-go; cyan and blue = free) laid over
    a drone orthophoto, and the dark no-data border around the photo.
    The image is padded to a square (no padding is treated as no-data) so the field is not stretched.
    Returns (no_go, valid) masks of size n x n, n = field_size * pixels_per_unit.
    """
    img = remove_overlay_lines(Image.open(path))
    if clean_path:
        img.save(clean_path)
    rgb = np.array(img.convert("RGB")).astype(float)
    hsv = np.array(img.convert("HSV")).astype(float) / 255.0
    hue, sat, val = hsv[..., 0] * 360, hsv[..., 1], hsv[..., 2]
    no_go = ((hue <= red_hue) | (hue >= 345)) & (sat > min_saturation) & (val > min_value)
    no_data = (val < 0.33) & (rgb[..., 2] > rgb[..., 0]) & (sat > 0.5)

    no_go = ~flood_from_border(~no_go)          # fill the dark-red centres inside each red ring
    no_data = flood_from_border(no_data)       # only the dark border, not dark shadows inside the photo

    h, w = no_go.shape
    side = max(h, w)
    sq_nogo = np.zeros((side, side), dtype=bool)
    sq_valid = np.zeros((side, side), dtype=bool)
    sq_nogo[:h, :w] = no_go
    sq_valid[:h, :w] = ~no_data
    n = field_size * pixels_per_unit
    to_n = lambda m: np.array(Image.fromarray(m.astype(np.uint8) * 255).resize((n, n), Image.NEAREST)) > 127
    return to_n(sq_nogo), to_n(sq_valid)


def risk_from_heatmap(path, hard_hue=75, free_hue=200):
    """
    Soft no-go cost from the heatmap: 0 for blue, rising through cyan and green to 1 at
    the yellow edge (which is already a hard no-go). Weighted by colour strength, so a
    faint overlay counts less. Same padding and size as mask_from_heatmap.
    """
    img = remove_overlay_lines(Image.open(path))
    hsv = np.array(img.convert("HSV")).astype(float) / 255.0
    hue, sat = hsv[..., 0] * 360, hsv[..., 1]
    risk = np.clip((free_hue - hue) / (free_hue - hard_hue), 0, 1) * np.clip(sat / 0.5, 0, 1)
    risk[hue > free_hue] = 0.0
    h, w = risk.shape
    side = max(h, w)
    sq = np.zeros((side, side))
    sq[:h, :w] = risk
    n = field_size * pixels_per_unit
    return np.array(Image.fromarray((sq * 255).astype(np.uint8)).resize((n, n), Image.BILINEAR)) / 255.0


def risk_value(risk, x, y):
    n = risk.shape[0]
    col = np.clip((np.asarray(x) * pixels_per_unit).astype(int), 0, n - 1)
    row = np.clip(((field_size - np.asarray(y)) * pixels_per_unit).astype(int), 0, n - 1)
    return risk[row, col]


def edge_risk(risk, x1, y1, x2, y2, steps=15):
    t = np.linspace(0, 1, steps)
    return float(risk_value(risk, x1 + (x2 - x1) * t, y1 + (y2 - y1) * t).mean())


def risk_weighted(adj, x, y, risk, lam):
    """Edge cost d * (1 + lambda * mean risk along the edge)."""
    out = []
    for u, nbrs in enumerate(adj):
        out.append({v: w * (1 + lam * edge_risk(risk, x[u], y[u], x[v], y[v])) for v, w in nbrs.items()})
    return out


def route_exposure(path, x, y, risk):
    """Risk exposure: sum over legs of length x mean risk, and the worst risk met."""
    exp, worst = 0.0, 0.0
    for a, b in zip(path, path[1:]):
        r = edge_risk(risk, x[a], y[a], x[b], y[b])
        exp += distance_between_points(x[a], y[a], x[b], y[b]) * r
        worst = max(worst, r)
    return float(exp), float(worst)


def fence_from_valid(valid, samples=4000, seed=0):
    """Convex hull (Andrew's monotone chain) of the photo footprint, in field coordinates."""
    rows, cols = np.nonzero(valid)
    rng = np.random.default_rng(seed)
    pick = rng.choice(len(rows), min(samples, len(rows)), replace=False)
    pts = sorted(set(zip((cols[pick] / pixels_per_unit).round(3), (field_size - rows[pick] / pixels_per_unit).round(3))))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    hull = lower[:-1] + upper[:-1]
    fx = np.array([p[0] for p in hull] + [hull[0][0]])
    fy = np.array([p[1] for p in hull] + [hull[0][1]])
    return fx, fy


def mask_value(mask, x, y):
    """Looks up the mask at field coordinates (y up)."""
    n = mask.shape[0]
    col = np.clip((np.asarray(x) * pixels_per_unit).astype(int), 0, n - 1)
    row = np.clip(((field_size - np.asarray(y)) * pixels_per_unit).astype(int), 0, n - 1)
    return mask[row, col]


def cell_nogo_fraction(mask, cx, cy):
    """Share of 37 sample points inside the hexagon that are no-go."""
    samples_x, samples_y = [cx], [cy]
    for ring, count in ((0.33, 6), (0.62, 12), (0.88, 18)):
        t = np.linspace(0, 2 * np.pi, count, endpoint=False)
        samples_x.extend(cx + ring * radius * np.cos(t))
        samples_y.extend(cy + ring * radius * np.sin(t))
    return mask_value(mask, np.array(samples_x), np.array(samples_y)).mean()


def segment_crosses_mask(mask, x1, y1, x2, y2, steps=25):
    t = np.linspace(0, 1, steps)
    return mask_value(mask, x1 + (x2 - x1) * t, y1 + (y2 - y1) * t).any()


# ---------------------------------------------------------------------------
# 4. Waypoint graph
# ---------------------------------------------------------------------------

def build_waypoint_graph(mask, fence_x, fence_y, shift_x=0.0, shift_y=0.0, rotation=0.0):
    """
    Waypoints = hexagon centres inside the fence.
    Free waypoints get graph nodes; edges join neighbouring hexagons
    (distance sqrt(3) * radius) when the straight line between them is free.
    """
    range_val = int(field_size / radius) + 2
    gx, gy = generate_honeycomb_centers(range_val, rotation)
    gx = gx + field_size / 2 + shift_x
    gy = gy + field_size / 2 + shift_y

    keep = points_in_polygon(gx, gy, fence_x, fence_y)
    wx, wy = gx[keep], gy[keep]

    fractions = np.array([cell_nogo_fraction(mask, x, y) for x, y in zip(wx, wy)])
    nogo = (fractions >= nogo_cell_fraction) | mask_value(mask, wx, wy)

    free_idx = np.flatnonzero(~nogo)
    node_x, node_y = wx[free_idx], wy[free_idx]

    step = np.sqrt(3) * radius
    adjacency = [dict() for _ in range(len(node_x))]
    for a in range(len(node_x)):
        d = distance_between_points(node_x[a], node_y[a], node_x, node_y)
        for b in np.flatnonzero((d > 0) & (d < step * 1.01)):
            if b in adjacency[a]:
                continue
            if segment_crosses_mask(mask, node_x[a], node_y[a], node_x[b], node_y[b]):
                continue
            adjacency[a][int(b)] = float(d[b])
            adjacency[int(b)][a] = float(d[b])

    return {
        "all_x": wx, "all_y": wy, "all_nogo": nogo,
        "x": node_x, "y": node_y, "adj": adjacency,
        "grid_x": gx, "grid_y": gy, "free_idx": free_idx, "keep_idx": np.flatnonzero(keep),
        "placement": {"shift_x": float(shift_x), "shift_y": float(shift_y), "rotation": float(rotation)},
    }


def largest_component(adjacency):
    seen = [-1] * len(adjacency)
    best = []
    for s in range(len(adjacency)):
        if seen[s] >= 0:
            continue
        comp, stack = [], [s]
        seen[s] = s
        while stack:
            u = stack.pop()
            comp.append(u)
            for v in adjacency[u]:
                if seen[v] < 0:
                    seen[v] = s
                    stack.append(v)
        if len(comp) > len(best):
            best = comp
    return sorted(best)


# ---------------------------------------------------------------------------
# 5. Point-to-point planners
# ---------------------------------------------------------------------------

def traceback(previous, start, goal):
    path = []
    node = goal
    while node is not None:
        path.append(node)
        node = previous.get(node)
    path.reverse()
    return path if path and path[0] == start else []


def path_length(path, x, y):
    return float(sum(distance_between_points(x[a], y[a], x[b], y[b]) for a, b in zip(path, path[1:])))


def dijkstra(adj, start, goal):
    distance = {start: 0.0}
    previous = {start: None}
    visited = set()
    queue = [(0.0, start)]
    while queue:
        d, u = heapq.heappop(queue)
        if u in visited:
            continue
        visited.add(u)
        if u == goal:
            break
        for v, w in adj[u].items():
            nd = d + w
            if v not in visited and nd < distance.get(v, np.inf):
                distance[v] = nd
                previous[v] = u
                heapq.heappush(queue, (nd, v))
    return traceback(previous, start, goal), len(visited)


def a_star(adj, x, y, start, goal):
    def heuristic(n):
        return distance_between_points(x[n], y[n], x[goal], y[goal])

    g_score = {start: 0.0}
    previous = {start: None}
    visited = set()
    queue = [(heuristic(start), 0.0, start)]
    while queue:
        f, g, u = heapq.heappop(queue)
        if u in visited:
            continue
        visited.add(u)
        if u == goal:
            break
        for v, w in adj[u].items():
            ng = g + w
            if v not in visited and ng < g_score.get(v, np.inf):
                g_score[v] = ng
                previous[v] = u
                heapq.heappush(queue, (ng + heuristic(v), ng, v))
    return traceback(previous, start, goal), len(visited)


def bfs(adj, start, goal):
    """Fewest hexagon steps; ignores edge lengths (all hex steps are equal here, so it is still shortest)."""
    previous = {start: None}
    queue = [start]
    head = 0
    while head < len(queue):
        u = queue[head]
        head += 1
        if u == goal:
            break
        for v in adj[u]:
            if v not in previous:
                previous[v] = u
                queue.append(v)
    return traceback(previous, start, goal), head


def greedy_best_first(adj, x, y, start, goal):
    """Always opens the waypoint closest to the goal. Fast, but the route is not guaranteed shortest."""
    previous = {start: None}
    visited = set()
    queue = [(distance_between_points(x[start], y[start], x[goal], y[goal]), start)]
    while queue:
        _, u = heapq.heappop(queue)
        if u in visited:
            continue
        visited.add(u)
        if u == goal:
            break
        for v in adj[u]:
            if v not in previous:
                previous[v] = u
                heapq.heappush(queue, (distance_between_points(x[v], y[v], x[goal], y[goal]), v))
    return traceback(previous, start, goal), len(visited)


class DStarLite:
    """
    D* Lite (Koenig and Likhachev, 2002) on the waypoint graph.
    It searches from the goal back to the robot, so when edge costs change
    (a new no-go zone is found) only the affected part of the search is redone.
    """

    def __init__(self, adj, x, y, start, goal):
        self.adj = [dict(a) for a in adj]
        self.x, self.y = x, y
        self.start, self.goal = start, goal
        self.km = 0.0
        self.g = {}
        self.rhs = {goal: 0.0}
        self.queue = []
        self.expanded = 0
        heapq.heappush(self.queue, (self.key(goal), goal))

    def h(self, a, b):
        return distance_between_points(self.x[a], self.y[a], self.x[b], self.y[b])

    def key(self, s):
        m = min(self.g.get(s, np.inf), self.rhs.get(s, np.inf))
        # rounded so that floating-point noise does not stop the search too early
        return (round(float(m + self.h(self.start, s) + self.km), 9), round(float(m), 9))

    def update_vertex(self, u):
        if u != self.goal:
            self.rhs[u] = min((w + self.g.get(v, np.inf) for v, w in self.adj[u].items()), default=np.inf)
        if self.g.get(u, np.inf) != self.rhs.get(u, np.inf):
            heapq.heappush(self.queue, (self.key(u), u))

    def compute_shortest_path(self):
        while self.queue:
            k_old, u = self.queue[0]
            g_u, rhs_u = self.g.get(u, np.inf), self.rhs.get(u, np.inf)
            if g_u == rhs_u:                      # stale entry
                heapq.heappop(self.queue)
                continue
            start_done = (self.rhs.get(self.start, np.inf) == self.g.get(self.start, np.inf))
            if k_old >= self.key(self.start) and start_done:
                break
            heapq.heappop(self.queue)
            k_new = self.key(u)
            if k_old < k_new:
                heapq.heappush(self.queue, (k_new, u))
                continue
            self.expanded += 1
            if g_u > rhs_u:
                self.g[u] = rhs_u
                for v in self.adj[u]:
                    self.update_vertex(v)
            else:
                self.g[u] = np.inf
                self.update_vertex(u)
                for v in self.adj[u]:
                    self.update_vertex(v)

    def path(self):
        if self.g.get(self.start, np.inf) == np.inf:
            return []
        path, node, guard = [self.start], self.start, 0
        while node != self.goal and guard < len(self.adj):
            node = min(self.adj[node], key=lambda v: self.adj[node][v] + self.g.get(v, np.inf))
            path.append(node)
            guard += 1
        return path

    def move_to(self, node):
        self.km += self.h(self.start, node)
        self.start = node

    def block_nodes(self, blocked):
        """New no-go cells: every edge touching them becomes impassable."""
        touched = set()
        for u in blocked:
            for v in list(self.adj[u]):
                self.adj[u][v] = np.inf
                self.adj[v][u] = np.inf
                touched.update((u, v))
        for u in touched:
            self.update_vertex(u)


def blocked_adjacency(adj, blocked):
    blocked = set(blocked)
    return [{} if u in blocked else {v: w for v, w in nbrs.items() if v not in blocked}
            for u, nbrs in enumerate(adj)]


# ---------------------------------------------------------------------------
# 6. Coverage tour (TSP over all free waypoints)
# ---------------------------------------------------------------------------

def all_pairs_shortest(adj, nodes):
    """Graph distances between every pair of waypoints, plus the routes."""
    index = {n: i for i, n in enumerate(nodes)}
    dist = np.full((len(nodes), len(nodes)), np.inf)
    prev = []
    for i, s in enumerate(nodes):
        d_s = {s: 0.0}
        p_s = {s: None}
        queue, done = [(0.0, s)], set()
        while queue:
            d, u = heapq.heappop(queue)
            if u in done:
                continue
            done.add(u)
            dist[i, index[u]] = d
            for v, w in adj[u].items():
                if d + w < d_s.get(v, np.inf):
                    d_s[v] = d + w
                    p_s[v] = u
                    heapq.heappush(queue, (d + w, v))
        prev.append(p_s)
    return dist, prev


def find_nearest_neighbor(current_waypoint, unvisited, dist):
    return min(unvisited, key=lambda w: dist[current_waypoint, w])


def solve_tsp_nearest_neighbor(dist, start=0):
    """Nearest neighbour on graph distances (Test_13 used broken straight-line distances)."""
    unvisited = set(range(len(dist)))
    unvisited.remove(start)
    order = [start]
    current = start
    while unvisited:
        current = find_nearest_neighbor(current, unvisited, dist)
        order.append(current)
        unvisited.remove(current)
    return order


def boustrophedon_order(nodes, x, y, rotation, start_idx):
    """
    Lawnmower order, the usual pattern for farm machinery: go along one row of
    hexagons, step to the next row, come back the other way.
    Rows follow the grid's own direction.
    """
    angle = np.deg2rad(hexagon_twist_angle + grid_twist_angle + rotation)
    px = np.array([x[n] for n in nodes])
    py = np.array([y[n] for n in nodes])
    u, v = rotate_points(px, py, -angle)          # into the grid's frame: columns are 1.5*radius apart
    col = np.round((u - u[0]) / (1.5 * radius)).astype(int)
    order = []
    for k, c in enumerate(sorted(set(col))):
        members = np.flatnonzero(col == c)
        members = members[np.argsort(v[members])]
        order.extend(members if k % 2 == 0 else members[::-1])
    order = [int(i) for i in order]
    s = order.index(start_idx)
    return order[s:] + order[:s]


def tour_through(members, dist, base):
    """Closed NN + 2-opt tour that starts and ends at the base."""
    idx = [base] + [m for m in members if m != base]
    sub = dist[np.ix_(idx, idx)]
    order = two_opt(solve_tsp_nearest_neighbor(sub, 0), sub)
    return [idx[i] for i in order], calculate_total_distance(order, sub)


def battery_subzones(dist, px, py, base, battery_limit):
    """
    Splits the waypoints into subzones, one flight per battery charge.
    Sweep heuristic: sort waypoints by angle around the base, keep adding them to the
    current subzone while its tour (base -> waypoints -> base) still fits the battery.
    """
    others = [i for i in range(len(dist)) if i != base]
    angles = np.arctan2(py[others] - py[base], px[others] - px[base])
    sweep = [others[i] for i in np.argsort(angles)]
    # start the sweep at the largest angular gap so a subzone does not wrap around
    gaps = np.diff(np.sort(angles), append=np.sort(angles)[0] + 2 * np.pi)
    cut = int(np.argmax(gaps)) + 1
    sweep = sweep[cut:] + sweep[:cut]

    zones, current = [], []
    for w in sweep:
        trial = current + [w]
        _, length = tour_through(trial, dist, base)
        if current and length > battery_limit:
            zones.append(current)
            current = [w]
        else:
            current = trial
    if current:
        zones.append(current)
    flights = []
    for z in zones:
        order, length = tour_through(z, dist, base)
        flights.append({"order": order, "length": length, "waypoints": len(z)})
    return flights


def battery_split(tour, dist, base, battery_limit):
    """
    Route first, split second: take the single best tour, then cut it into flights
    (base -> a run of consecutive stops -> base) so each fits one charge, with the fewest
    charges and then the shortest total distance. Dynamic programming over the cut points, O(n^2).
    The idea of planning one tour and inserting recharging stops follows Alyassi et al.,
    "Autonomous Recharging and Flight Mission Planning for Battery-Operated Autonomous
    Drones", IEEE T-ASE 2023.
    """
    k = tour.index(base)
    stops = (tour[k:] + tour[:k])[1:]
    n = len(stops)
    best = [(0, 0.0)] + [(np.inf, np.inf)] * n          # (flights, distance): fewest charges first
    cut = [0] * (n + 1)
    for j in range(1, n + 1):
        run = 0.0
        for i in range(j, 0, -1):                      # flight covers stops[i-1 .. j-1]
            if i < j:
                run += dist[stops[i - 1], stops[i]]
            cost = dist[base, stops[i - 1]] + run + dist[stops[j - 1], base]
            if cost > battery_limit and i < j:
                break
            if cost > battery_limit:
                continue
            option = (best[i - 1][0] + 1, best[i - 1][1] + cost)
            if option < best[j]:
                best[j] = option
                cut[j] = i - 1
    flights, j = [], n
    while j > 0:
        i = cut[j]
        members = stops[i:j]
        order = [base] + members
        length = float(sum(dist[a, b] for a, b in zip(order, order[1:] + order[:1])))
        flights.append({"order": order, "length": length, "waypoints": len(members)})
        j = i
    return flights[::-1]


def calculate_total_distance(order, dist, closed=True):
    total = sum(dist[a, b] for a, b in zip(order, order[1:]))
    if closed:
        total += dist[order[-1], order[0]]
    return float(total)


def two_opt(order, dist, max_rounds=50):
    """2-opt on a closed tour. Graph distances are symmetric, so reversing a segment is safe."""
    order = list(order)
    n = len(order)
    for _ in range(max_rounds):
        improved = False
        for i in range(1, n - 1):
            a, b = order[i - 1], order[i]
            for k in range(i + 1, n):
                c, d = order[k], order[(k + 1) % n]
                delta = dist[a, c] + dist[b, d] - dist[a, b] - dist[c, d]
                if delta < -1e-9:
                    order[i:k + 1] = reversed(order[i:k + 1])
                    b = order[i]
                    improved = True
        if not improved:
            break
    return order


def or_opt(order, dist):
    """Moves chains of 1-3 waypoints to a better place in the closed tour (first improvement)."""
    order = list(order)
    n = len(order)
    improved = True
    while improved:
        improved = False
        for seg in (1, 2, 3):
            for i in range(1, n - seg + 1):
                prev_i, first, last = order[i - 1], order[i], order[i + seg - 1]
                nxt = order[(i + seg) % n]
                removed = dist[prev_i, first] + dist[last, nxt] - dist[prev_i, nxt]
                rest = order[:i] + order[i + seg:]
                chain = order[i:i + seg]
                best_gain, best_j, best_rev = 1e-9, None, False
                for j in range(len(rest)):
                    a, b = rest[j], rest[(j + 1) % len(rest)]
                    add = dist[a, first] + dist[last, b] - dist[a, b]
                    add_r = dist[a, last] + dist[first, b] - dist[a, b]
                    if removed - add > best_gain:
                        best_gain, best_j, best_rev = removed - add, j, False
                    if removed - add_r > best_gain:
                        best_gain, best_j, best_rev = removed - add_r, j, True
                if best_j is not None:
                    chain = chain[::-1] if best_rev else chain
                    order = rest[:best_j + 1] + chain + rest[best_j + 1:]
                    if order[0] != rest[0]:
                        k = order.index(rest[0])
                        order = order[k:] + order[:k]
                    improved = True
                    break
            if improved:
                break
    return order


def improve_tour(order, dist):
    """2-opt and Or-opt in turn until neither finds a shorter tour."""
    best = calculate_total_distance(order, dist)
    while True:
        order = or_opt(two_opt(order, dist), dist)
        length = calculate_total_distance(order, dist)
        if length > best - 1e-9:
            return order
        best = length


def turn_angle(ax, ay, bx, by, cx, cy):
    """Heading change at b when flying a -> b -> c, in radians (0 = straight on, pi = U-turn)."""
    v1x, v1y, v2x, v2y = bx - ax, by - ay, cx - bx, cy - by
    n1, n2 = np.hypot(v1x, v1y), np.hypot(v2x, v2y)
    if n1 == 0 or n2 == 0:
        return 0.0
    return float(np.arccos(np.clip((v1x * v2x + v1y * v2y) / (n1 * n2), -1, 1)))


def tour_turns(order, px, py):
    n = len(order)
    return [turn_angle(px[order[k - 1]], py[order[k - 1]], px[order[k]], py[order[k]],
                       px[order[(k + 1) % n]], py[order[(k + 1) % n]]) for k in range(n)]


def tour_energy(order, dist, px, py, beta):
    """E = path length + beta * total turning (radians). Stop costs are the same for every tour."""
    turns = tour_turns(order, px, py)
    return calculate_total_distance(order, dist) + beta * sum(turns), turns


def energy_two_opt(order, dist, px, py, beta, max_rounds=40):
    """
    2-opt on the energy E. Reversing order[i..k] keeps every turn inside the segment
    (both headings flip), so only the turns at i-1, i, k and k+1 change.
    """
    order = list(order)
    n = len(order)

    def turn_at(o, p):
        a, b, c = o[(p - 1) % n], o[p % n], o[(p + 1) % n]
        return turn_angle(px[a], py[a], px[b], py[b], px[c], py[c])

    for _ in range(max_rounds):
        improved = False
        for i in range(1, n - 2):
            for k in range(i + 1, n - 1):
                a, b, c, d = order[i - 1], order[i], order[k], order[k + 1]
                d_len = dist[a, c] + dist[b, d] - dist[a, b] - dist[c, d]
                if d_len > beta * 2 * np.pi:          # cannot pay off even with the best turns
                    continue
                spots = {(i - 1) % n, i, k, (k + 1) % n}
                before = sum(turn_at(order, q) for q in spots)
                new = order[:i] + order[i:k + 1][::-1] + order[k + 1:]
                after = sum(turn_at(new, q) for q in spots)
                if d_len + beta * (after - before) < -1e-9:
                    order = new
                    improved = True
        if not improved:
            break
    return order


def energy_battery_split(tour, dist, px, py, base, beta, battery_limit, reserve=0.0):
    """
    Cuts one tour into flights by energy (length + beta x turning), each starting and ending at
    the base, so every flight uses at most (1 - reserve) of the battery. The reserve is kept for
    emergencies. Dynamic programming over cut points: fewest flights, then least energy.
    """
    k = tour.index(base)
    stops = (tour[k:] + tour[:k])[1:]
    n = len(stops)
    usable = battery_limit * (1 - reserve)
    turn = [0.0] * n
    for q in range(1, n - 1):
        a, b, c = stops[q - 1], stops[q], stops[q + 1]
        turn[q] = turn_angle(px[a], py[a], px[b], py[b], px[c], py[c])
    pre_turn = np.concatenate([[0.0], np.cumsum(turn)])
    pre_len = np.concatenate([[0.0], np.cumsum([dist[stops[q], stops[q + 1]] for q in range(n - 1)])])

    def end_turn(a, b, c):
        return turn_angle(px[a], py[a], px[b], py[b], px[c], py[c])

    def flight_energy(i, j):                     # stops[i..j], inclusive
        length = dist[base, stops[i]] + (pre_len[j] - pre_len[i]) + dist[stops[j], base]
        if i == j:
            turning = end_turn(base, stops[i], base)
        else:
            turning = (end_turn(base, stops[i], stops[i + 1]) + end_turn(stops[j - 1], stops[j], base)
                       + (pre_turn[j] - pre_turn[i + 1]))
        return length + beta * turning, length

    best = [(0, 0.0)] + [(np.inf, np.inf)] * n
    cut = [0] * (n + 1)
    for j in range(1, n + 1):
        for i in range(j, 0, -1):
            e, _ = flight_energy(i - 1, j - 1)
            if e > usable:
                if i < j:
                    break
                continue
            option = (best[i - 1][0] + 1, best[i - 1][1] + e)
            if option < best[j]:
                best[j] = option
                cut[j] = i - 1
    flights, j = [], n
    while j > 0:
        i = cut[j]
        if best[j][0] == np.inf:
            return []                             # some stop cannot be reached and back on one charge
        e, length = flight_energy(i, j - 1)
        flights.append({"order": [base] + stops[i:j], "energy": float(e), "length": float(length),
                        "waypoints": j - i})
        j = i
    return flights[::-1]


def safe_landing(adj, x, y, risk):
    """Safe emergency landing hexagons: all six neighbours free and low risk underfoot."""
    safe = [u for u in range(len(adj)) if len(adj[u]) == 6 and (risk is None or risk_value(risk, x[u], y[u]) < 0.3)]
    dist = [np.inf] * len(adj)
    queue = [(0.0, u) for u in safe]
    for u in safe:
        dist[u] = 0.0
    heapq.heapify(queue)
    while queue:
        d, u = heapq.heappop(queue)
        if d > dist[u]:
            continue
        for v, w in adj[u].items():
            if d + w < dist[v]:
                dist[v] = d + w
                heapq.heappush(queue, (d + w, v))
    return safe, dist


def expand_tour(order, nodes, prev):
    """Turns the waypoint order into the real route along graph edges (around no-go zones)."""
    route = [nodes[order[0]]]
    for a, b in zip(order, order[1:] + order[:1]):
        leg = traceback(prev[a], nodes[a], nodes[b]) or [nodes[a], nodes[b]]   # no detour exists: fly over
        route.extend(leg[1:])
    return route


def straight_legs_crossing_nogo(order, nodes, x, y, mask):
    count = 0
    for a, b in zip(order, order[1:] + order[:1]):
        p, q = nodes[a], nodes[b]
        if segment_crosses_mask(mask, x[p], y[p], x[q], y[q]):
            count += 1
    return count


def coverage_tour(adj, nodes, start):
    """NN + 2-opt tour over `nodes` (graph distances). Returns order, length, route, dist, prev."""
    dist, prev = all_pairs_shortest(adj, nodes)
    s_idx = nodes.index(start)
    nn_order = solve_tsp_nearest_neighbor(dist, s_idx)
    opt_order = two_opt(nn_order, dist)
    return {"nn_order": nn_order, "order": opt_order, "dist": dist, "prev": prev,
            "nn_length": calculate_total_distance(nn_order, dist),
            "length": calculate_total_distance(opt_order, dist),
            "route": expand_tour(opt_order, nodes, prev)}


# ---------------------------------------------------------------------------
# 7. Grid placement: fit the most hexagons into one path
# ---------------------------------------------------------------------------
#
# The original research question (Problem Statement.docx): move and rotate the
# grid so the fence holds the most waypoints. Here the score is the number of
# free hexagons one path can reach (largest connected part of the free graph),
# and ties are broken by the shortest coverage tour. A coarse search over shifts
# and twists is followed by Monte Carlo refinement around the best placement.

def area_coverage(graph, mask, fence_x, fence_y, comp=None, step=0.4):
    """
    Share of the free area inside the fence that lies in a hexagon the drone stops at.
    Every point belongs to the hexagon of its nearest grid centre, so a point is covered
    when that centre is a visited waypoint. Also reported for the border strip
    (points within one hexagon radius of the fence), where coverage is usually lost.
    """
    g = np.arange(step / 2, field_size, step)
    px, py = np.meshgrid(g, g)
    px, py = px.ravel(), py.ravel()
    inside = points_in_polygon(px, py, fence_x, fence_y) & ~mask_value(mask, px, py)
    px, py = px[inside], py[inside]

    gx, gy = graph["grid_x"], graph["grid_y"]
    near = (gx > -2 * radius) & (gx < field_size + 2 * radius) & (gy > -2 * radius) & (gy < field_size + 2 * radius)
    cand = np.flatnonzero(near)
    nearest = np.empty(len(px), dtype=int)
    for k in range(0, len(px), 4000):
        dx = px[k:k + 4000, None] - gx[cand][None, :]
        dy = py[k:k + 4000, None] - gy[cand][None, :]
        nearest[k:k + 4000] = cand[np.argmin(dx * dx + dy * dy, axis=1)]

    visited_nodes = comp if comp is not None else range(len(graph["x"]))
    visited_grid = set(int(graph["keep_idx"][graph["free_idx"][n]]) for n in visited_nodes)
    covered = np.array([i in visited_grid for i in nearest])

    # distance of each point to the fence boundary
    d = np.full(len(px), np.inf)
    for i in range(len(fence_x) - 1):
        ax, ay, bx, by = fence_x[i], fence_y[i], fence_x[i + 1], fence_y[i + 1]
        vx, vy = bx - ax, by - ay
        t = np.clip(((px - ax) * vx + (py - ay) * vy) / (vx * vx + vy * vy + 1e-12), 0, 1)
        d = np.minimum(d, np.hypot(px - (ax + t * vx), py - (ay + t * vy)))
    border = d < radius
    return float(covered.mean()), float(covered[border].mean()) if border.any() else 1.0


def connected_restriction(graph):
    comp = largest_component(graph["adj"])
    comp_set = set(comp)
    adj = [{v: w for v, w in nbrs.items() if v in comp_set} if u in comp_set else {}
           for u, nbrs in enumerate(graph["adj"])]
    return comp, adj


def lattice_shift(u, v, rotation):
    """Shift inside one period of the hexagon lattice (u, v in [0, 1))."""
    total = np.deg2rad(hexagon_twist_angle + grid_twist_angle + rotation)
    sx, sy = rotate_points(u * 1.5 * radius, v * np.sqrt(3) * radius, total)
    return float(sx), float(sy)


def evaluate_placement(mask, fence_x, fence_y, u, v, rotation):
    sx, sy = lattice_shift(u, v, rotation)
    graph = build_waypoint_graph(mask, fence_x, fence_y, sx, sy, rotation)
    comp, adj = connected_restriction(graph)
    extra = PLACEMENT_EXTRA(graph, comp) if PLACEMENT_EXTRA is not None else 0
    return {"u": u, "v": v, "rotation": rotation, "graph": graph, "comp": comp, "adj": adj,
            "count": len(comp) + extra}


def tour_length_for(c):
    if "tour_length" not in c:
        x, y = c["graph"]["x"], c["graph"]["y"]
        start = min(c["comp"], key=lambda n: (y[n], x[n]))
        t = coverage_tour(c["adj"], c["comp"], start)
        c["tour_length"] = calculate_total_distance(improve_tour(t["order"], t["dist"]), t["dist"])
    return c["tour_length"]


PLACEMENT_EXTRA = None   # optional f(graph, comp) -> photo stops a placement gets beyond its hexagons (case 14's
                         # edge stops by the fence), so the search counts them when it compares placements


def placement_search(mask, fence_x, fence_y, method, budget=250, seed=1):
    """
    Searches shifts (u, v inside one lattice period) and extra twists (0-60 degrees,
    the hexagon repeats every 60) for the placement with the most hexagons in one path.
      grid        : even steps over twist and shift
      monte_carlo : random placements
      genetic     : population of placements, tournament selection, blend crossover
                    (as in Test_13's crossover), mutation, the best two kept each generation
    Returns the best (u, v, twist, count) and how the best count grew per evaluation.
    """
    rng = np.random.default_rng(seed)
    history, best = [], None

    def score(u, v, rot):
        nonlocal best
        sx, sy = lattice_shift(u, v, rot)
        graph = build_waypoint_graph(mask, fence_x, fence_y, sx, sy, rot)
        comp = largest_component(graph["adj"])
        count = len(comp) + (PLACEMENT_EXTRA(graph, comp) if PLACEMENT_EXTRA is not None else 0)
        if best is None or count > best[3]:
            best = (u, v, rot, count)
        history.append(best[3])
        return count

    if method == "grid":
        rots = np.linspace(0, 60, 10, endpoint=False)
        steps = int(round(np.sqrt(budget / len(rots))))
        for rot in rots:
            for u in np.arange(steps) / steps:
                for v in np.arange(steps) / steps:
                    score(float(u), float(v), float(rot))
    elif method == "monte_carlo":
        for _ in range(budget):
            score(float(rng.random()), float(rng.random()), float(rng.random() * 60))
    elif method == "genetic":
        population_size = 25
        generations = budget // population_size
        population = [(rng.random(), rng.random(), rng.random() * 60) for _ in range(population_size)]
        fitness = [score(*ind) for ind in population]
        for _ in range(generations - 1):
            ranked = sorted(range(population_size), key=lambda i: -fitness[i])
            children = [population[ranked[0]], population[ranked[1]]]          # elitism
            child_fit = [fitness[ranked[0]], fitness[ranked[1]]]
            while len(children) < population_size:
                a, b = (max(rng.choice(population_size, 3, replace=False), key=lambda i: fitness[i])
                        for _ in range(2))
                alpha = rng.random()
                pa, pb = population[a], population[b]
                child = [alpha * pa[k] + (1 - alpha) * pb[k] for k in range(3)]
                child[0] = (child[0] + rng.normal(0, 0.06)) % 1.0
                child[1] = (child[1] + rng.normal(0, 0.06)) % 1.0
                child[2] = (child[2] + rng.normal(0, 3.0)) % 60
                children.append(tuple(float(c) for c in child))
                child_fit.append(score(*children[-1]))
            population, fitness = children, child_fit
    return best, history


def optimize_grid_placement(mask, fence_x, fence_y, budget=250):
    """Runs the three searches with the same budget; keeps the overall best (ties: shorter tour)."""
    t0 = time.perf_counter()
    searches = {}
    for method in ("grid", "monte_carlo", "genetic"):
        t1 = time.perf_counter()
        b, hist = placement_search(mask, fence_x, fence_y, method, budget)
        first = int(np.argmax(np.array(hist) >= b[3])) + 1
        searches[method] = {"best_count": b[3], "evaluations": len(hist), "found_at": first,
                            "seconds": time.perf_counter() - t1, "u": b[0], "v": b[1], "rotation": b[2],
                            "history": hist}
    finalists = [evaluate_placement(mask, fence_x, fence_y, r["u"], r["v"], r["rotation"]) for r in searches.values()]
    for c in finalists:
        c["coverage"], c["border_coverage"] = area_coverage(c["graph"], mask, fence_x, fence_y, c["comp"])
    # most hexagons first; then, among placements within 2 points of the best border coverage,
    # the shortest coverage path
    top = max(c["count"] for c in finalists)
    finalists = [c for c in finalists if c["count"] == top]
    best_border = max(c["border_coverage"] for c in finalists)
    finalists = [c for c in finalists if c["border_coverage"] >= best_border - 0.02]
    best = min(finalists, key=tour_length_for)
    return best, searches, time.perf_counter() - t0


# ---------------------------------------------------------------------------
# 8. Experiment
# ---------------------------------------------------------------------------

def timed(fn, repeats):
    t0 = time.perf_counter()
    for _ in range(repeats):
        out = fn()
    return out, (time.perf_counter() - t0) / repeats * 1000.0


def run(mask_path=None, out_json="results.json", repeats=30, optimize=True, battery_limit=180.0,
        heatmap_path=None, budget=250, turn_cost=2.0):
    img, valid_ref, (fence_x, fence_y) = make_reference_field()
    risk = None
    if heatmap_path:
        no_go, valid = mask_from_heatmap(heatmap_path, clean_path=str(out_json).replace(".json", "_clean.png"))
        risk = risk_from_heatmap(heatmap_path)
        mask = no_go | ~valid                       # outside the photo counts as no-go
        fence_x, fence_y = fence_from_valid(valid)
        water = steep = None
    elif mask_path:
        mask = load_mask(mask_path)
        water = steep = None
    else:
        mask, water, steep, roads = segment_field(img, valid_ref)     # water = vegetation, steep = building here
        risk = risk_from_field(water, steep, roads)
        Image.fromarray(img).save(str(out_json).replace(".json", "_field.png"))

    # Baseline = the Test_13 placement (no shift, no extra twist)
    baseline = evaluate_placement(mask, fence_x, fence_y, 0.0, 0.0, 0.0)
    tour_length_for(baseline)
    if optimize:
        best, searches, t_search = optimize_grid_placement(mask, fence_x, fence_y, budget)
    else:
        best, searches, t_search = baseline, {}, 0.0
    if "coverage" not in best:
        best["coverage"], best["border_coverage"] = area_coverage(best["graph"], mask, fence_x, fence_y, best["comp"])
    baseline["coverage"], baseline["border_coverage"] = area_coverage(baseline["graph"], mask, fence_x, fence_y,
                                                                      baseline["comp"])
    graph, comp, adj = best["graph"], best["comp"], best["adj"]
    x, y = graph["x"], graph["y"]

    # Start = lowest free waypoint, goal = highest free waypoint (opposite ends of the fence)
    start = min(comp, key=lambda n: (y[n], x[n]))
    goal = max(comp, key=lambda n: (y[n], -x[n]))

    results = {"field": {
        "waypoints_in_fence": int(len(graph["all_x"])),
        "no_go_waypoints": int(graph["all_nogo"].sum()),
        "free_waypoints": int(len(x)),
        "free_waypoints_connected": int(len(comp)),
        "edges": int(sum(len(a) for a in adj) // 2),
        "hex_radius": radius,
        "start": int(start), "goal": int(goal),
    }}
    results["placement"] = {
        "baseline": {"hexagons_in_one_path": baseline["count"],
                     "free_hexagons": int(len(baseline["graph"]["x"])),
                     "tour_length": baseline["tour_length"],
                     "hexagons_per_100": 100 * baseline["count"] / baseline["tour_length"],
                     "area_coverage": baseline["coverage"], "border_coverage": baseline["border_coverage"]},
        "optimized": {"hexagons_in_one_path": best["count"], "free_hexagons": int(len(x)),
                      "tour_length": best["tour_length"],
                      "hexagons_per_100": 100 * best["count"] / best["tour_length"],
                      "area_coverage": best["coverage"], "border_coverage": best["border_coverage"],
                      **graph["placement"]},
        "searches": searches, "search_seconds": t_search,
    }

    # --- point to point ---------------------------------------------------
    (p_dij, e_dij), t_dij = timed(lambda: dijkstra(adj, start, goal), repeats)
    (p_ast, e_ast), t_ast = timed(lambda: a_star(adj, x, y, start, goal), repeats)

    (p_bfs, e_bfs), t_bfs = timed(lambda: bfs(adj, start, goal), repeats)
    (p_gbf, e_gbf), t_gbf = timed(lambda: greedy_best_first(adj, x, y, start, goal), repeats)

    def dstar_initial():
        planner = DStarLite(adj, x, y, start, goal)
        planner.compute_shortest_path()
        return planner
    dstar, t_dst = timed(dstar_initial, repeats)
    p_dst = dstar.path()
    e_dst = dstar.expanded

    results["point_to_point"] = {
        "Dijkstra": {"length": path_length(p_dij, x, y), "expanded": e_dij, "ms": t_dij, "path": p_dij},
        "A*": {"length": path_length(p_ast, x, y), "expanded": e_ast, "ms": t_ast, "path": p_ast},
        "D* Lite": {"length": path_length(p_dst, x, y), "expanded": e_dst, "ms": t_dst, "path": p_dst},
        "BFS": {"length": path_length(p_bfs, x, y), "expanded": e_bfs, "ms": t_bfs, "path": p_bfs},
        "Greedy best-first": {"length": path_length(p_gbf, x, y), "expanded": e_gbf, "ms": t_gbf, "path": p_gbf},
        "straight_line": float(distance_between_points(x[start], y[start], x[goal], y[goal])),
    }

    # --- replanning: a new no-go zone appears ahead of the robot -----------
    # The drone flies 30% of the way, then finds a new no-go patch on its route:
    # small = one hexagon (a tree, an animal), large = that hexagon and its neighbours.
    # A patch is only used if the goal can still be reached.
    moved = p_dst[: max(2, int(len(p_dst) * 0.3))]
    robot = moved[-1]

    def replan_case(large):
        blocked, new_adj = [], adj
        for k in range(len(moved) + 2, len(p_dst) - 1):
            ahead = p_dst[k]
            patch = [ahead] + list(adj[ahead]) if large else [ahead]
            trial = [b for b in patch if b not in moved and b != goal]
            trial_adj = blocked_adjacency(adj, trial)
            if dijkstra(trial_adj, robot, goal)[0]:
                blocked, new_adj = trial, trial_adj
                break

        def dstar_replan():
            planner = DStarLite(adj, x, y, start, goal)
            planner.compute_shortest_path()
            planner.move_to(robot)
            before = planner.expanded
            planner.block_nodes(blocked)
            t0 = time.perf_counter()
            planner.compute_shortest_path()
            return planner, planner.expanded - before, (time.perf_counter() - t0) * 1000.0

        reps = []
        for _ in range(repeats):
            planner, e_rep, ms = dstar_replan()
            reps.append(ms)
        p_rep = planner.path()
        (p_arep, e_arep), t_arep = timed(lambda: a_star(new_adj, x, y, robot, goal), repeats)
        (p_drep, e_drep), t_drep = timed(lambda: dijkstra(new_adj, robot, goal), repeats)
        return {
            "robot_at": int(robot), "blocked": [int(b) for b in blocked], "driven": [int(m) for m in moved],
            "D* Lite (repair)": {"length": path_length(p_rep, x, y), "expanded": e_rep,
                                 "ms": float(np.mean(reps)), "path": p_rep},
            "A* (from scratch)": {"length": path_length(p_arep, x, y), "expanded": e_arep, "ms": t_arep, "path": p_arep},
            "Dijkstra (from scratch)": {"length": path_length(p_drep, x, y), "expanded": e_drep, "ms": t_drep,
                                        "path": p_drep},
        }

    results["replanning"] = replan_case(large=True)
    results["replanning_small"] = replan_case(large=False)

    # --- coverage tour ------------------------------------------------------
    # Every free waypoint is visited. Legs go around no-go zones; flying over one is
    # allowed only when no detour exists (a pocket of waypoints walled in by no-go zones).
    nodes = list(range(len(x)))
    t0 = time.perf_counter()
    dist, prev = all_pairs_shortest(graph["adj"], nodes)
    must_fly_over = np.isinf(dist)
    dist[must_fly_over] = np.hypot(x[:, None] - x[None, :], y[:, None] - y[None, :])[must_fly_over]
    t_apsp = (time.perf_counter() - t0) * 1000.0
    s_idx = nodes.index(start)
    nn_order, t_nn = timed(lambda: solve_tsp_nearest_neighbor(dist, s_idx), 3)
    opt_order, t_opt = timed(lambda: two_opt(nn_order, dist), 1)
    rotation = graph["placement"]["rotation"]
    bou_order, t_bou = timed(lambda: boustrophedon_order(nodes, x, y, rotation, s_idx), 3)
    bou_opt, t_bou_opt = timed(lambda: improve_tour(bou_order, dist), 1)
    nn_full, t_nn_full = timed(lambda: improve_tour(nn_order, dist), 1)
    best_order = min((nn_full, bou_opt), key=lambda o: calculate_total_distance(o, dist))
    best_route = expand_tour(best_order, nodes, prev)
    nn_full_route = expand_tour(nn_full, nodes, prev)
    bou_route = expand_tour(bou_order, nodes, prev)
    bou_opt_route = expand_tour(bou_opt, nodes, prev)
    nn_route = expand_tour(nn_order, nodes, prev)
    opt_route = expand_tour(opt_order, nodes, prev)
    lower_bound = len(nodes) * np.sqrt(3) * radius     # a closed tour needs one hex step per waypoint

    # Test_13 approach for comparison: nearest neighbour on straight lines that ignore no-go zones
    eu = np.hypot(x[nodes][:, None] - x[nodes][None, :], y[nodes][:, None] - y[nodes][None, :])
    old_order = solve_tsp_nearest_neighbor(eu, s_idx)

    # Drone allowed to fly over no-go zones: it only skips stopping there,
    # so legs are straight lines between any two waypoints.
    fly_nodes = list(range(len(x)))
    fly_dist = np.hypot(x[:, None] - x[None, :], y[:, None] - y[None, :])
    fs_idx = fly_nodes.index(start)
    fly_nn = solve_tsp_nearest_neighbor(fly_dist, fs_idx)
    fly_bou = boustrophedon_order(fly_nodes, x, y, graph["placement"]["rotation"], fs_idx)
    fly_opt, t_fly = timed(lambda: min((improve_tour(fly_nn, fly_dist), improve_tour(fly_bou, fly_dist),
                                        improve_tour(best_order, fly_dist)),
                                       key=lambda o: calculate_total_distance(o, fly_dist)), 1)

    # Battery: split into subzones that each fit one charge (both flight modes)
    battery = battery_limit
    # Base (take-off and charging point) = the waypoint with the smallest worst-case distance
    base_idx = int(np.argmin(dist.max(axis=1)))
    fly_base = nodes[base_idx]
    avoid_flights = battery_subzones(dist, x[nodes], y[nodes], base_idx, battery)
    fly_flights = battery_subzones(fly_dist, x, y, fly_base, battery)
    split_flights = battery_split(best_order, dist, base_idx, battery)
    for fl in split_flights:
        fl["route"] = expand_tour(fl["order"], nodes, prev)
        fl["stops"] = [nodes[i] for i in fl["order"]]
    for fl in avoid_flights:
        fl["route"] = expand_tour(fl["order"], nodes, prev)
        fl["stops"] = [nodes[i] for i in fl["order"]]
    for fl in fly_flights:
        fl["stops"] = fl["order"]

    def overflights(order):
        return int(sum(must_fly_over[a, b] for a, b in zip(order, order[1:] + order[:1])))

    results["coverage"] = {
        "waypoints": len(nodes), "pockets_needing_overflight": int(len(x) - len(comp)),
        "overflights_in_best_tour": overflights(best_order),
        "lower_bound": float(lower_bound),
        "all_pairs_ms": t_apsp,
        "Nearest neighbour": {"length": calculate_total_distance(nn_order, dist), "ms": t_nn,
                              "revisits": len(nn_route) - 1 - len(nodes), "route": nn_route},
        "NN + 2-opt": {"length": calculate_total_distance(opt_order, dist), "ms": t_opt,
                       "revisits": len(opt_route) - 1 - len(nodes), "route": opt_route},
        "Boustrophedon (lawnmower)": {"length": calculate_total_distance(bou_order, dist), "ms": t_bou,
                                      "revisits": len(bou_route) - 1 - len(nodes), "route": bou_route},
        "NN + 2-opt + Or-opt": {"length": calculate_total_distance(nn_full, dist), "ms": t_nn_full,
                                "revisits": len(nn_full_route) - 1 - len(nodes), "route": nn_full_route},
        "Boustrophedon + 2-opt + Or-opt": {"length": calculate_total_distance(bou_opt, dist), "ms": t_bou_opt,
                                           "revisits": len(bou_opt_route) - 1 - len(nodes), "route": bou_opt_route},
        "best": {"length": calculate_total_distance(best_order, dist),
                 "revisits": len(best_route) - 1 - len(nodes), "route": best_route,
                 "hexagons_per_100": 100 * len(nodes) / calculate_total_distance(best_order, dist)},
        "Fly over no-go (best)": {"length": calculate_total_distance(fly_opt, fly_dist),
                                        "nn_length": calculate_total_distance(fly_nn, fly_dist),
                                        "ms": t_fly, "stops": fly_opt},
        "battery_limit": battery, "base": int(nodes[base_idx]),
        "out_of_range_go_around": int((2 * dist[base_idx] > battery).sum()),
        "Battery subzones (go around no-go)": avoid_flights,
        "Battery: one tour split at recharges": split_flights,
        "Battery subzones (fly over no-go)": fly_flights,
        "Old (straight lines, Test_13 style)": {
            "length_if_flown_straight": calculate_total_distance(old_order, eu),
            "legs_crossing_no_go": straight_legs_crossing_nogo(old_order, nodes, x, y, mask),
            "order": [nodes[i] for i in old_order]},
    }

    # --- soft no-go costs: trade distance against risk ----------------------
    if risk is not None:
        results["risk"] = {"lambdas": {}}
        for lam in (0, 1, 3, 10):
            wadj = risk_weighted(adj, x, y, risk, lam)
            (p_r, e_r), t_r = timed(lambda: a_star(wadj, x, y, start, goal), 5)
            exposure, worst = route_exposure(p_r, x, y, risk)
            results["risk"]["lambdas"][str(lam)] = {
                "length": path_length(p_r, x, y), "exposure": exposure, "worst_risk": worst,
                "expanded": e_r, "ms": t_r, "path": p_r}
        step = max(1, risk.shape[0] // 120)
        risk_grid = risk[::step, ::step].round(3).tolist()
    else:
        risk_grid = None

    # --- energy-aware coverage: turns cost battery ---------------------------
    beta = turn_cost
    starts = {"Shortest path (NN + 2-opt + Or-opt)": nn_full,
              "Lawnmower + 2-opt + Or-opt": bou_opt,
              "Lawnmower rows": bou_order}
    energy = {"beta": beta}
    for name, order in starts.items():
        e0, turns0 = tour_energy(order, dist, x[nodes], y[nodes], beta)
        opt, t_e = timed(lambda: energy_two_opt(order, dist, x[nodes], y[nodes], beta), 1)
        e1, turns1 = tour_energy(opt, dist, x[nodes], y[nodes], beta)
        energy[name] = {
            "before": {"length": calculate_total_distance(order, dist), "turning_deg": float(np.degrees(sum(turns0))),
                       "turns": int(sum(t > 0.05 for t in turns0)), "energy": e0},
            "energy 2-opt": {"length": calculate_total_distance(opt, dist), "turning_deg": float(np.degrees(sum(turns1))),
                             "turns": int(sum(t > 0.05 for t in turns1)), "energy": e1, "ms": t_e,
                             "route": expand_tour(opt, nodes, prev)}}
    results["energy"] = energy

    # --- emergency stops ------------------------------------------------------
    best_energy_name = min((k for k in energy if k != "beta"), key=lambda k: energy[k]["energy 2-opt"]["energy"])
    e_route = energy[best_energy_name]["energy 2-opt"]["route"]
    # order of the best-energy tour, as indices into nodes
    e_order = energy_two_opt(starts[best_energy_name], dist, x[nodes], y[nodes], beta)
    emergency = {"reserve": 0.2, "battery_limit": battery}
    for res in (0.0, 0.2):
        fl = energy_battery_split(e_order, dist, x[nodes], y[nodes], base_idx, beta, battery, res)
        for f in fl:
            f["route"] = expand_tour(f["order"], nodes, prev)
        emergency[f"flights_reserve_{int(res * 100)}"] = fl
    safe, to_safe = safe_landing(graph["adj"], x, y, risk)
    emergency["safe_landing"] = [int(u) for u in safe]
    for label, route in (("shortest path", best_route), ("lowest-energy path", e_route)):
        d = [to_safe[u] for u in route if np.isfinite(to_safe[u])]
        emergency[label] = {"worst_to_safe": float(max(d)) if d else None,
                            "mean_to_safe": float(np.mean(d)) if d else None,
                            "stops_next_to_safe": float(np.mean([x_ <= np.sqrt(3) * radius + 1e-6 for x_ in d])) if d else None}
    results["emergency"] = emergency

    data = {
        "results": results,
        "nodes": {"x": x.tolist(), "y": y.tolist()},
        "cells": {"x": graph["all_x"].tolist(), "y": graph["all_y"].tolist(),
                  "nogo": graph["all_nogo"].astype(int).tolist()},
        "edges": [[u, v] for u in range(len(adj)) for v in adj[u] if u < v],
        "fence": {"x": fence_x.tolist(), "y": fence_y.tolist()},
        "params": {"radius": radius, "field_size": field_size, "rotation": graph["placement"]["rotation"]},
        "risk_grid": risk_grid,
    }
    bg = baseline["graph"]
    b_start = min(baseline["comp"], key=lambda n: (bg["y"][n], bg["x"][n]))
    b_tour = coverage_tour(baseline["adj"], baseline["comp"], b_start)
    # Old method on the old placement: nearest neighbour on straight lines, no-go zones ignored
    bnodes = baseline["comp"]
    bx, by = bg["x"][bnodes], bg["y"][bnodes]
    beu = np.hypot(bx[:, None] - bx[None, :], by[:, None] - by[None, :])
    b_old = solve_tsp_nearest_neighbor(beu, bnodes.index(b_start))
    old_crossing = []
    for i, j in zip(b_old, b_old[1:] + b_old[:1]):
        p_, q_ = bnodes[i], bnodes[j]
        old_crossing.append(bool(segment_crosses_mask(mask, bg["x"][p_], bg["y"][p_], bg["x"][q_], bg["y"][q_])))
    results["placement"]["baseline"]["old_method_length"] = calculate_total_distance(b_old, beu)
    results["placement"]["baseline"]["old_method_legs_crossing_no_go"] = int(sum(old_crossing))
    data["baseline"] = {
        "old_order": [bnodes[i] for i in b_old], "old_crossing": old_crossing,
        "nodes": {"x": bg["x"].tolist(), "y": bg["y"].tolist()},
        "cells": {"x": bg["all_x"].tolist(), "y": bg["all_y"].tolist(), "nogo": bg["all_nogo"].astype(int).tolist()},
        "connected": baseline["comp"], "route": b_tour["route"], "start": int(b_start),
        "tour_length": b_tour["length"],
        "rotation": 0.0,
    }
    with open(out_json, "w") as f:
        json.dump(data, f, default=int)
    return data, img, mask, water, steep


def print_report(data):
    r = data["results"]
    f = r["field"]
    b, o = r["placement"]["baseline"], r["placement"]["optimized"]
    print(f"Grid placement search ({r['placement']['search_seconds']:.1f} s)")
    for m, v in r["placement"]["searches"].items():
        print(f"  {m:<12} best {v['best_count']} hexagons, found after {v['found_at']} of {v['evaluations']} placements")
    print(f"  Test_13 placement: {b['hexagons_in_one_path']} hexagons in one path, tour {b['tour_length']:.1f}, "
          f"{b['hexagons_per_100']:.1f} hexagons per 100 units, area covered {100 * b['area_coverage']:.1f}%, "
          f"border strip {100 * b['border_coverage']:.1f}%")
    print(f"  optimized        : {o['hexagons_in_one_path']} hexagons in one path, tour {o['tour_length']:.1f}, "
          f"{o['hexagons_per_100']:.1f} hexagons per 100 units "
          f"(shift {o['shift_x']:.2f}, {o['shift_y']:.2f}, twist +{o['rotation']:.1f} deg), "
          f"area covered {100 * o['area_coverage']:.1f}%, border strip {100 * o['border_coverage']:.1f}%\n")
    print(f"Waypoints in fence: {f['waypoints_in_fence']} | no-go: {f['no_go_waypoints']} | "
          f"free: {f['free_waypoints']} (connected: {f['free_waypoints_connected']}) | edges: {f['edges']}")
    print("\nStart to goal (straight line %.1f)" % r["point_to_point"]["straight_line"])
    print(f"{'method':<26}{'length':>9}{'expanded':>10}{'ms':>9}")
    for name in ("Dijkstra", "A*", "D* Lite", "BFS", "Greedy best-first"):
        m = r["point_to_point"][name]
        print(f"{name:<26}{m['length']:>9.2f}{m['expanded']:>10}{m['ms']:>9.3f}")
    for key, label in (("replanning_small", "one hexagon"), ("replanning", "seven hexagons")):
        print(f"\nReplanning after a new no-go zone appears ({label})")
        for name in ("D* Lite (repair)", "A* (from scratch)", "Dijkstra (from scratch)"):
            m = r[key][name]
            print(f"{name:<26}{m['length']:>9.2f}{m['expanded']:>10}{m['ms']:>9.3f}")
    c = r["coverage"]
    print(f"\nCoverage tour over {c['waypoints']} waypoints (lower bound {c['lower_bound']:.1f})")
    for name in ("Nearest neighbour", "NN + 2-opt", "NN + 2-opt + Or-opt",
                 "Boustrophedon (lawnmower)", "Boustrophedon + 2-opt + Or-opt"):
        m = c[name]
        print(f"{name:<32}{m['length']:>9.2f}  revisits {m['revisits']:>3}  {m['ms']:.1f} ms")
    fo = c["Fly over no-go (best)"]
    print(f"{'Fly over no-go (best)':<26}{fo['length']:>9.2f}  (drone only skips stopping on no-go)")
    for name in ("Battery subzones (go around no-go)", "Battery subzones (fly over no-go)",
                 "Battery: one tour split at recharges"):
        fl = c[name]
        print(f"{name} ({c['battery_limit']:.0f} per charge): {len(fl)} flights, total "
              f"{sum(f['length'] for f in fl):.0f}: " + ", ".join(f"{f['waypoints']} stops/{f['length']:.0f}" for f in fl))
    if "risk" in r:
        print("\nSoft no-go cost (A*, cost = d * (1 + lambda * risk))")
        for lam, m in r["risk"]["lambdas"].items():
            print(f"  lambda {lam:>3}: length {m['length']:.1f}, exposure {m['exposure']:.1f}, worst risk {m['worst_risk']:.2f}")
    en = r["energy"]
    print(f"\nEnergy (E = length + {en['beta']} x turning in radians)")
    for name, v in en.items():
        if name == "beta":
            continue
        b0, b1 = v["before"], v["energy 2-opt"]
        print(f"  {name:<38} E {b0['energy']:.1f} -> {b1['energy']:.1f} | length {b0['length']:.1f} -> {b1['length']:.1f}"
              f" | turning {b0['turning_deg']:.0f} -> {b1['turning_deg']:.0f} deg | turns {b0['turns']} -> {b1['turns']}")
    em = r.get("emergency")
    if em:
        print(f"\nEmergency stops (battery {em['battery_limit']:.0f}, energy units)")
        for key, label in (("flights_reserve_0", "no reserve"), ("flights_reserve_20", "20% reserve")):
            fl = em[key]
            print(f"  {label:<12}: {len(fl)} flights, " + ", ".join(f"{f['waypoints']} stops/{f['energy']:.0f}" for f in fl))
        print(f"  safe landing hexagons: {len(em['safe_landing'])}")
        for label in ("shortest path", "lowest-energy path"):
            v = em[label]
            print(f"  {label:<20}: worst distance to safe landing {v['worst_to_safe']:.1f}, mean {v['mean_to_safe']:.2f}, "
                  f"{100 * v['stops_next_to_safe']:.0f}% of the route within one hexagon of one")
    old = c["Old (straight lines, Test_13 style)"]
    print(f"Old straight-line tour: {old['legs_crossing_no_go']} legs cross a no-go zone")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--mask", help="segmentation mask image (white = no-go)")
    parser.add_argument("--out", default="results.json")
    parser.add_argument("--no-optimize", action="store_true", help="keep the Test_13 grid placement")
    parser.add_argument("--battery", type=float, default=180.0, help="flight length one charge allows")
    parser.add_argument("--heatmap", help="segmentation heatmap over a drone photo (red/orange = no-go)")
    parser.add_argument("--field-size", type=int, default=field_size, help="field width in units (hexagon radius is 2)")
    parser.add_argument("--budget", type=int, default=250, help="placements each search may try")
    parser.add_argument("--turn-cost", type=float, default=2.0, help="energy of turning 1 radian, in distance units")
    args = parser.parse_args()
    field_size = args.field_size
    data, *_ = run(args.mask, args.out, optimize=not args.no_optimize, battery_limit=args.battery,
                   heatmap_path=args.heatmap, budget=args.budget, turn_cost=args.turn_cost)
    print_report(data)
