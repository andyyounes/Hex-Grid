"""
Planning window: shows the on-site plan being made, step by step, while the drone hovers.

  1. the segmented photo in field units: no-go area and fence
  2. the hexagon grid, redrawn every time the placement search finds a placement with more hexagons
  3. the three tours (nearest neighbour, lawnmower, spiral) with their energies, the winner thicker
  4. the battery flights in colour, with the base

The planner runs in a second thread and only hands over data; drawing happens in the main thread, which
OpenCV needs on Windows. With save_dir, the last picture of each step is saved there.
"""
import os
import time

import numpy as np

COLORS = [(57, 70, 230), (143, 157, 42), (87, 53, 29), (97, 162, 244), (229, 93, 155), (85, 85, 85),
          (40, 180, 99), (200, 120, 30), (150, 60, 200), (30, 140, 200)]          # BGR
TOUR_COLORS = {"nearest neighbour": (180, 120, 40), "lawnmower": (40, 140, 40), "spiral (outer to inner)": (40, 40, 200)}


class PlanView:
    def __init__(self, show=True, save_dir=None, size=640, title="Planning", prefix=""):
        self.show_window, self.save_dir, self.size, self.title, self.prefix = show, save_dir, size, title, prefix
        self.stage, self.text, self.version, self.drawn = 0, "waiting for the photo", 0, -1
        self.mask = self.fence = self.grid = self.tours = self.flights = None
        self.field_size, self.rotation, self.started = 1, 0.0, time.time()
        self.saved = []

    # ---- called by the planner thread
    def field(self, mask, fence_x, fence_y, field_size):
        self.mask, self.fence, self.field_size = mask, (np.asarray(fence_x), np.asarray(fence_y)), field_size
        self._next(1, f"1. Photo segmented: no-go area in grey, fence in black")

    def grid_found(self, graph, comp, method, tries):
        nodes = sorted(comp)
        self.grid = (np.asarray(graph["x"])[nodes], np.asarray(graph["y"])[nodes],
                     np.asarray(graph["all_x"])[np.asarray(graph["all_nogo"], bool)],
                     np.asarray(graph["all_y"])[np.asarray(graph["all_nogo"], bool)])
        self.rotation = graph["placement"]["rotation"]
        names = {"grid": "even grid", "monte_carlo": "Monte Carlo", "genetic": "genetic algorithm"}
        self._next(2, f"2. Grid search ({names.get(method, method)}): best {len(nodes)} hexagons after {tries} tries")

    def tours_done(self, tours, pick):
        self.tours = (tours, pick)
        e = ", ".join(f"{n.split(' (')[0]} {en:.0f}" for n, en, _, _ in tours)
        self._next(3, f"3. Tours compared (energy): {e}; using {tours[pick][0]}")

    def flights_done(self, flights, base_xy, method):
        self.flights = (flights, base_xy)
        self._next(4, f"4. {len(flights)} battery flights ({method}), base marked with a star")

    def _next(self, stage, text):
        if stage != self.stage and self.stage > 0 and self.save_dir:
            self.save()                                   # keep the last picture of the step before
        self.stage, self.text = stage, text
        self.version += 1

    # ---- called by the main thread
    def _px(self, x, y):
        k = (self.size - 50) / self.field_size
        return int(25 + x * k), int(self.size - 25 - y * k)

    def render(self):
        import cv2
        s = self.size
        img = np.full((s + 40, s, 3), 255, np.uint8)
        view = img[40:]
        if self.mask is not None:
            n = self.mask.shape[0]
            m = cv2.resize(self.mask.astype(np.uint8) * 255, (s - 50, s - 50), interpolation=cv2.INTER_NEAREST)
            view[25:s - 25, 25:s - 25][m > 0] = (190, 190, 190)
            fx, fy = self.fence
            pts = np.array([self._px(x, y) for x, y in zip(fx, fy)], np.int32)
            cv2.polylines(view, [pts], True, (0, 0, 0), 2, cv2.LINE_AA)
        if self.grid is not None and self.stage >= 2:
            gx, gy, nx_, ny_ = self.grid
            r = 2.0 * (s - 50) / self.field_size * 0.95
            for x, y in zip(nx_, ny_):
                self._hexagon(view, x, y, r, (120, 120, 120), -1)
            for x, y in zip(gx, gy):
                self._hexagon(view, x, y, r, (200, 200, 200), 1)
        if self.tours is not None and self.stage == 3:
            tours, pick = self.tours
            for i, (name, _, xs, ys) in enumerate(tours):
                pts = np.array([self._px(x, y) for x, y in zip(xs, ys)], np.int32)
                cv2.polylines(view, [pts], True, TOUR_COLORS.get(name, (0, 0, 0)), 3 if i == pick else 1,
                              cv2.LINE_AA)
        if self.flights is not None and self.stage >= 4:
            flights, (bx, by) = self.flights
            for i, (xs, ys) in enumerate(flights):
                pts = np.array([self._px(x, y) for x, y in zip(xs, ys)], np.int32)
                cv2.polylines(view, [pts], False, COLORS[i % len(COLORS)], 2, cv2.LINE_AA)
            cv2.drawMarker(view, self._px(bx, by), (0, 0, 0), cv2.MARKER_STAR, 22, 2)
        cv2.putText(img, self.text, (10, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1, cv2.LINE_AA)
        cv2.putText(img, f"{time.time() - self.started:.0f} s", (10, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                    (90, 90, 90), 1, cv2.LINE_AA)
        return img

    def _hexagon(self, img, x, y, r_px, color, thick):
        import cv2
        t = np.deg2rad(self.rotation) + np.arange(6) * np.pi / 3
        cx, cy = self._px(x, y)
        pts = np.array([[cx + r_px * np.cos(a), cy - r_px * np.sin(a)] for a in t], np.int32)
        if thick < 0:
            cv2.fillPoly(img, [pts], color, cv2.LINE_AA)
        else:
            cv2.polylines(img, [pts], True, color, thick, cv2.LINE_AA)

    def show(self):
        if self.version == self.drawn:
            return
        self.drawn = self.version
        self.last = self.render()
        if self.show_window:
            try:
                import cv2
                cv2.imshow(self.title, self.last)
                cv2.waitKey(1)
            except Exception:
                self.show_window = False                  # no screen: keep saving only

    def save(self):
        if not self.save_dir:
            return
        import cv2
        img = self.render()
        os.makedirs(self.save_dir, exist_ok=True)
        name = f"{self.prefix}planning_{self.stage}.png"
        cv2.imwrite(os.path.join(self.save_dir, name), img)
        self.saved.append(name)

    def close(self, save=True):
        if save:
            self.save()
        if self.show_window:
            try:
                import cv2
                cv2.destroyWindow(self.title)
            except Exception:
                pass
