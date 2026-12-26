"""
Live map: an OpenCV window that draws the field from above while the drones fly.

Each drone is a numbered dot with its trail and height, and every hexagon fills with the colour of the drone
that photographed it. Used by cases 14 and 15 (`--live-map`).
"""
import math

import numpy as np

COLORS_HEX = ["#e63946", "#1d3557", "#2a9d8f", "#f4a261", "#9b5de5", "#8d6e63", "#00b4d8", "#555555"]
BGR = [tuple(int(h[i:i + 2], 16) for i in (5, 3, 1)) for h in COLORS_HEX]


class LiveMap:
    def __init__(self, field, scale, hexes, rotation=0.0, hex_radius_m=0.5, size=640, every=5,
                 title="Live map", pads=(), nogo=(), skipped=()):
        """hexes: {node: (x, y)} hexagon centres in metres. The fence comes from the scene (field_scene)."""
        import field_scene as fs
        edges, _, _ = fs.field_geometry(field, scale)
        pts = [p for e in edges for p in e] + list(hexes.values()) + list(pads) + list(nogo)
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        span = max(max(xs) - min(xs), max(ys) - min(ys)) + 2.0
        self.lo = np.array([(max(xs) + min(xs)) / 2 - span / 2, (max(ys) + min(ys)) / 2 - span / 2])  # centred
        self.size, self.k, self.every, self.title = size, (size - 60) / span, max(1, every), title
        self.top = 70                                               # room for the legend above the map
        self.hexes, self.rot, self.r = dict(hexes), rotation, hex_radius_m
        self.trails, self.tick, self.done = {}, 0, {}
        import cv2
        self.cv2 = cv2
        self.base = np.full((size + self.top, size, 3), 255, np.uint8)
        for xy in nogo:                                              # no-go: trees, lakes, buildings
            cv2.fillPoly(self.base, [self._hex_at(xy)], (150, 150, 150), cv2.LINE_AA)
        for xy in skipped:                                           # free but cut off from the rest
            cv2.polylines(self.base, [self._hex_at(xy)], True, (150, 150, 150), 1, cv2.LINE_AA)
            q = self.px(xy)
            cv2.line(self.base, (q[0] - 4, q[1] - 4), (q[0] + 4, q[1] + 4), (150, 150, 150), 1)
        for n in self.hexes:
            cv2.polylines(self.base, [self._hex(n)], True, (205, 205, 205), 1, cv2.LINE_AA)
        self.n_nogo, self.n_skip = len(nogo), len(skipped)
        for a, b in edges:
            cv2.line(self.base, self.px(a), self.px(b), (0, 0, 0), 2, cv2.LINE_AA)
        for i, p in enumerate(pads):
            q = self.px(p)
            cv2.rectangle(self.base, (q[0] - 5, q[1] - 5), (q[0] + 5, q[1] + 5), BGR[i % len(BGR)], -1)
        self.layer = self.base.copy()

    def px(self, p):
        return (int(round(30 + (p[0] - self.lo[0]) * self.k)),
                int(round(self.top + self.size - 30 - (p[1] - self.lo[1]) * self.k)))

    def _hex(self, n):
        return self._hex_at(self.hexes[n])

    def _hex_at(self, xy):
        x, y = xy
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
        for mk in getattr(self, "markers", []):                    # scenario extras: (x, y, radius m, BGR, label)
            x_, y_, r_, col_, lab_ = mk
            q = self.px((x_, y_))
            rp = max(3, int(round(r_ * self.k)))
            cv2.circle(img, q, rp, col_, 2, cv2.LINE_AA)
            cv2.putText(img, lab_, (q[0] + rp + 3, q[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.42, col_, 1, cv2.LINE_AA)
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
        lx = self.size - 230                                         # legend
        for k_, (txt, fill, edge) in enumerate([("still to photograph", (255, 255, 255), (170, 170, 170)),
                                                ("no-go: trees, lakes, buildings", (150, 150, 150), (150, 150, 150)),
                                                ("photographed (drone colour)", tuple(int(255 - 0.45 * (255 - c))
                                                                                      for c in BGR[0]), (170, 170, 170))]):
            yy = 12 + 18 * k_
            cv2.rectangle(img, (lx, yy), (lx + 12, yy + 12), fill, -1)
            cv2.rectangle(img, (lx, yy), (lx + 12, yy + 12), edge, 1)
            cv2.putText(img, txt, (lx + 18, yy + 11), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 1, cv2.LINE_AA)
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
            try:
                import plot_results as pr
                path = pr.writable_path(path)
            except ImportError:
                pass
            self.cv2.imwrite(path, self.last)

    def close(self):
        try:
            self.cv2.destroyWindow(self.title)
        except Exception:
            pass
