"""
Live map: an OpenCV window that draws the field from above while the drones fly.

Each drone is a numbered dot with its trail and height, and every hexagon fills with the colour of the drone
that photographed it. Used by cases 14 and 15 (`--live-map`).
"""
import math

import numpy as np

COLORS_HEX = ["#e63946", "#1d3557", "#2a9d8f", "#f4a261", "#9b5de5", "#555555"]
BGR = [tuple(int(h[i:i + 2], 16) for i in (5, 3, 1)) for h in COLORS_HEX]


class LiveMap:
    def __init__(self, field, scale, hexes, rotation=0.0, hex_radius_m=0.5, size=640, every=5,
                 title="Live map", pads=()):
        """hexes: {node: (x, y)} hexagon centres in metres. The fence comes from the scene (field_scene)."""
        import field_scene as fs
        edges, _, _ = fs.field_geometry(field, scale)
        pts = [p for e in edges for p in e] + list(hexes.values()) + list(pads)
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        self.lo = np.array([min(xs) - 1.0, min(ys) - 1.0])
        span = max(max(xs) - min(xs), max(ys) - min(ys)) + 2.0
        self.size, self.k, self.every, self.title = size, (size - 60) / span, max(1, every), title
        self.hexes, self.rot, self.r = dict(hexes), rotation, hex_radius_m
        self.trails, self.tick, self.done = {}, 0, {}
        import cv2
        self.cv2 = cv2
        self.base = np.full((size, size, 3), 255, np.uint8)
        for n in self.hexes:
            cv2.polylines(self.base, [self._hex(n)], True, (205, 205, 205), 1, cv2.LINE_AA)
        for a, b in edges:
            cv2.line(self.base, self.px(a), self.px(b), (0, 0, 0), 2, cv2.LINE_AA)
        for i, p in enumerate(pads):
            q = self.px(p)
            cv2.rectangle(self.base, (q[0] - 5, q[1] - 5), (q[0] + 5, q[1] + 5), BGR[i % len(BGR)], -1)
        self.layer = self.base.copy()

    def px(self, p):
        return (int(round(30 + (p[0] - self.lo[0]) * self.k)),
                int(round(self.size - 30 - (p[1] - self.lo[1]) * self.k)))

    def _hex(self, n):
        x, y = self.hexes[n]
        t = np.deg2rad(self.rot) + np.arange(6) * math.pi / 3
        return np.array([self.px((x + 0.96 * self.r * math.cos(a), y + 0.96 * self.r * math.sin(a))) for a in t],
                        np.int32)

    def photographed(self, node, drone):
        """Fill a hexagon in the colour of the drone that photographed it."""
        if node in self.hexes and node not in self.done:
            self.done[node] = drone
            col = BGR[drone % len(BGR)]
            light = tuple(int(255 - 0.45 * (255 - c)) for c in col)
            self.cv2.fillPoly(self.layer, [self._hex(node)], light, self.cv2.LINE_AA)
            self.cv2.polylines(self.layer, [self._hex(node)], True, (205, 205, 205), 1, self.cv2.LINE_AA)

    def update(self, positions, status=None, t=None, force=False):
        """positions: list of (x, y, z) per drone, in metres."""
        for i, p in enumerate(positions):
            tr = self.trails.setdefault(i, [])
            if p is not None and p[2] > 0.15 and (not tr or math.dist(tr[-1], p[:2]) > 0.05):
                tr.append((float(p[0]), float(p[1])))
            if len(tr) > 4000:
                del tr[:1000]
        self.tick += 1
        if self.tick % self.every and not force:
            return
        cv2 = self.cv2
        img = self.layer.copy()
        for i, tr in self.trails.items():
            if len(tr) > 1:
                cv2.polylines(img, [np.array([self.px(q) for q in tr], np.int32)], False, BGR[i % len(BGR)], 1,
                              cv2.LINE_AA)
        for i, p in enumerate(positions):
            if p is None:
                continue
            q = self.px(p)
            cv2.circle(img, q, 9, BGR[i % len(BGR)], -1, cv2.LINE_AA)
            cv2.circle(img, q, 9, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.putText(img, str(i + 1), (q[0] - 4, q[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
            cv2.putText(img, f"{p[2]:.1f} m", (q[0] + 11, q[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                        BGR[i % len(BGR)], 1, cv2.LINE_AA)
        y = 18
        head = f"{len(self.done)} of {len(self.hexes)} hexagons photographed"
        if t is not None:
            head = f"t = {t / 60:.1f} min   " + head
        cv2.putText(img, head, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
        for i, s in enumerate(status or []):
            y += 18
            cv2.putText(img, f"drone {i + 1}: {s}", (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, BGR[i % len(BGR)], 1,
                        cv2.LINE_AA)
        cv2.imshow(self.title, img)
        cv2.waitKey(1)
        self.last = img

    def save(self, path):
        if getattr(self, "last", None) is not None:
            self.cv2.imwrite(path, self.last)

    def close(self):
        try:
            self.cv2.destroyWindow(self.title)
        except Exception:
            pass
