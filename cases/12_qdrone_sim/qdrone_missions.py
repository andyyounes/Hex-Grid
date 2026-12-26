"""
Case 12: fly the planned missions with a Quanser QDrone 2 in Quanser Interactive Labs (QLabs).

Every flight from case 4 (lowest-energy tour cut into flights with a 20% battery reserve)
is flown waypoint by waypoint: take off at the base, follow the planned route (which goes
around no-go zones), hover at each hexagon centre on its first visit, return and land.

Two backends share the same controller:
  --backend qlabs      a QDrone 2 in QLabs (open the QDrone 2 Plane workspace first; the script builds the fence and no-go zones;
                       needs Quanser's qvl Python library and a QLabs licence)
  --backend kinematic  a stand-in drone: point mass whose velocity follows the command with a first-order
                       lag (tau) and an acceleration limit, optionally pushed by a steady wind

Controller (both backends): the drone holds yaw at 0. A PID position controller (outer loop) turns
the position error e = w - p into a velocity command; the drone's own flight controller (inner loop:
QLabs' QDrone 2 model, or the stand-in's velocity lag) follows that command:

    v_cmd = Kp e + Ki ∫ e dt - Kd v                     (stop points; Kp 2.0, Ki 1.0, Kd 0.3; D on measured velocity)
    v_cmd = v_max (w - p) / |w - p|                         (points it passes straight through)

|v_cmd| is capped at v_max, and the integral only runs within 0.4 m of the point, below 0.3 m/s and
while the command is not capped (anti-windup). A stop counts as reached once the drone is within 8 cm and slower than
0.1 m/s; it then holds the point under the same controller for the hover time. --controller p drops the
I and D terms. v_cmd is rotated into the body frame with the measured yaw before it is sent.
The log of every flight (time, position, speed, collisions) goes to logs/<field>/flight_XX.json.
analyse.py then fits the flight times to the energy model of case 4.

Run from the repository root:
  python cases/12_qdrone_sim/qdrone_missions.py --backend kinematic
  python cases/12_qdrone_sim/qdrone_missions.py --backend qlabs --field test_field --flights 1
"""
import argparse
import json
import math
import os
import time

import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
HERE = os.path.dirname(os.path.abspath(__file__))
CASES = {"test_field": "01_test_field", "real_field": "02_real_field"}


# --------------------------------------------------------------------------- missions

def load_missions(field, scale):
    """Flights as lists of (x, y, hover) in metres, centred on the field middle."""
    with open(os.path.join(ROOT, "cases", CASES[field], "results.json")) as f:
        d = json.load(f)
    x, y = np.array(d["nodes"]["x"]), np.array(d["nodes"]["y"])
    size = d["params"]["field_size"]
    cells = d["cells"]
    to_m = lambda px, py: ((px - size / 2) * scale, (py - size / 2) * scale)
    flights = []
    for fl in d["results"]["emergency"]["flights_reserve_20"]:
        route = list(fl["route"])
        if route[-1] != route[0]:
            route.append(route[0])
        todo = set(fl["order"][1:])
        pts = []
        for n in route:
            mx, my = to_m(x[n], y[n])
            pts.append((mx, my, n in todo))
            todo.discard(n)
        flights.append({"points": pts, "nodes": route, "planned_length_m": fl["length"] * scale,
                        "planned_energy": fl["energy"], "stops": len(fl["order"]) - 1})
    markers = [(*to_m(cx, cy), bool(ng)) for cx, cy, ng in zip(cells["x"], cells["y"], cells["nogo"])]
    return flights, markers, d["params"]["radius"] * scale


# --------------------------------------------------------------------------- backends

class KinematicDrone:
    """Stand-in quadrotor: velocity follows the command with lag tau and an acceleration limit, plus wind."""

    realtime = False

    def __init__(self, a_max=1.5, tau=0.35, wind=(0.0, 0.0)):
        self.p = np.zeros(3)
        self.v = np.zeros(3)
        self.yaw = 0.0
        self.a_max, self.tau = a_max, tau
        self.wind = np.array([wind[0], wind[1], 0.0])

    def start(self, x, y):
        self.p = np.array([x, y, 0.0])
        self.v = np.zeros(3)

    def step(self, v_body, dt):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        v_world = np.array([c * v_body[0] - s * v_body[1], s * v_body[0] + c * v_body[1], v_body[2]])
        dv = (v_world - self.v) * (min(1.0, dt / self.tau) if self.tau > 0 else 1.0)
        n = np.linalg.norm(dv)
        if n > self.a_max * dt:
            dv *= self.a_max * dt / n
        self.v += dv
        drift = self.wind if self.p[2] > 0.1 else 0.0
        self.p += (self.v + drift) * dt
        self.p[2] = max(self.p[2], 0.0)
        return self.p.copy(), self.yaw, self.v + drift, False

    def stop(self):
        pass


class QLabsShapeDrone(KinematicDrone):
    """For QLabs installs without the QDrone 2 library: the stand-in drone model, drawn live in QLabs as a
    drone built from basic shapes (body, four rotor discs). Works in any open workspace, such as the QCar plane."""

    realtime = True
    BODY_ID = 9000

    def __init__(self, field=None, scale=0.25, free_markers=False, base=(0.0, 0.0), wind=(0.0, 0.0), qlabs=None,
                 index=0, camera=True):
        super().__init__(wind=wind)
        from qvl.basic_shape import QLabsBasicShape
        if qlabs is None:
            from qvl.qlabs import QuanserInteractiveLabs
            qlabs = QuanserInteractiveLabs()
            if not qlabs.open("localhost"):
                raise SystemExit("Could not connect to QLabs. Open QLabs and an open workspace (such as the plane), "
                                 "then run this again.")
            qlabs.destroy_all_spawned_actors()
            if field:
                import field_scene
                print(f"placed {field_scene.build_scene(qlabs, field, scale, pads=[base], free_markers=free_markers)} shapes")
            if camera:
                overview_camera(qlabs, field, scale)
        self.qlabs = qlabs
        colors = [[0.9, 0.2, 0.25], [0.15, 0.25, 0.45], [0.15, 0.6, 0.55], [0.95, 0.6, 0.3]]
        self.parts = []
        first = self.BODY_ID + 10 * index
        for j, (dx, dy, size, color) in enumerate([(0, 0, [0.3, 0.3, 0.08], colors[index % 4])] +
                                                  [(sx * 0.17, sy * 0.17, [0.18, 0.18, 0.02], [0.1, 0.1, 0.1])
                                                   for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1))]):
            sh = QLabsBasicShape(qlabs)
            kind = QLabsBasicShape.SHAPE_CUBE if j == 0 else QLabsBasicShape.SHAPE_CYLINDER
            sh.spawn_id(actorNumber=first + j, location=[base[0] + dx, base[1] + dy, 0.04], rotation=[0, 0, 0],
                        scale=size, configuration=kind, waitForConfirmation=True)
            sh.set_material_properties(color=color, roughness=0.5, metallic=False, waitForConfirmation=False)
            sh.set_enable_collisions(False, waitForConfirmation=False)
            self.parts.append((sh, dx, dy, size))

    def _draw(self):
        for sh, dx, dy, size in self.parts:
            sh.set_transform(location=[float(self.p[0] + dx), float(self.p[1] + dy), float(self.p[2] + 0.04)],
                             rotation=[0, 0, 0], scale=size, waitForConfirmation=False)

    def start(self, x, y):
        super().start(x, y)
        self._draw()

    def step(self, v_body, dt):
        out = super().step(v_body, dt)
        self._draw()
        return out

    def stop(self):
        pass


def overview_camera(qlabs, field, scale):
    """A free camera looking down at the field from the south, if this qvl has one."""
    try:
        from qvl.free_camera import QLabsFreeCamera
        import field_scene
        edges, _, _ = field_scene.field_geometry(field, scale) if field else ([((10, 10), (10, 10))], None, None)
        half = max(max(abs(c) for e in edges for p in e for c in p), 5.0)
        cam = QLabsFreeCamera(qlabs)
        cam.spawn_degrees(location=[0, -1.6 * half, 1.5 * half], rotation=[0, 45, 90])
        cam.possess()
    except Exception as e:                                   # the scene still works without it
        print("free camera not set:", e)


class QLabsDrone:
    """A QDrone 2 in Quanser Interactive Labs, through Quanser's qvl library."""

    realtime = True

    def __init__(self, field=None, scale=0.25, free_markers=False, camera="overhead", base=(0.0, 0.0),
                 photo_camera="downward", photo_size=None, live=(), live_every=4, qlabs=None):
        from qvl.qlabs import QuanserInteractiveLabs
        from qvl.qdrone2 import QLabsQDrone2
        if qlabs is not None:                          # an open connection with the scene already built
            self.qlabs, field = qlabs, None
        else:
            self.qlabs = QuanserInteractiveLabs()
            if not self.qlabs.open("localhost"):
                raise SystemExit("Could not connect to QLabs. Open QLabs, pick the QDrone 2 Plane workspace, "
                                 "then run this again.")
            self.qlabs.destroy_all_spawned_actors()
        if field:
            import field_scene
            print(f"placed {field_scene.build_scene(self.qlabs, field, scale, pads=[base], free_markers=free_markers)} shapes")
        self.drone = QLabsQDrone2(self.qlabs)
        self.drone.spawn_id(actorNumber=0, location=[base[0], base[1], 0], rotation=[0, 0, 0], waitForConfirmation=True)
        d = self.drone
        self.camera = {"trailing": d.VIEWPOINT_TRAILING, "overhead": d.VIEWPOINT_OVERHEAD,
                       "downward": d.VIEWPOINT_DOWNWARD, "front": d.VIEWPOINT_RGB}[camera]
        self.photo_cam = {"downward": d.CAMERA_DOWNWARD, "front": d.CAMERA_RGB}[photo_camera] if photo_camera else None
        cams = {"downward": d.CAMERA_DOWNWARD, "front": d.CAMERA_RGB, "left": d.CAMERA_CSI_LEFT,
                "back": d.CAMERA_CSI_BACK, "right": d.CAMERA_CSI_RIGHT, "depth": d.CAMERA_DEPTH}
        self.live = [(name, cams[name]) for name in live]
        self.live_every, self._tick, self.overlay = max(1, live_every), 0, ""
        if photo_size:                       # otherwise each camera keeps QLabs' own resolution
            for cam in {self.photo_cam, *(c for _, c in self.live)} - {None}:
                d.set_image_capture_resolution(cam, width=photo_size[0], height=photo_size[1])
        self._warned_black = False
        d.possess(self.camera)

    def capture(self, path):
        """Saves one photo from the photo camera as a JPG. Returns True if a photo was saved."""
        if self.photo_cam is None:
            return False
        import cv2
        ok, _, img = self.drone.get_image(self.photo_cam)
        if ok and img is not None:
            self._check_black(img)
            return bool(cv2.imwrite(path, img))
        return False

    def _check_black(self, img):
        if not self._warned_black and int(img.max()) < 8:
            self._warned_black = True
            print("warning: the camera returned a black image. If you set --photo-size, try without it.")

    def show_live(self):
        """Every live_every steps, grabs a frame from each live camera and shows them side by side in one
        OpenCV window, with the flight status written on top."""
        if not self.live:
            return
        self._tick += 1
        if self._tick % self.live_every:
            return
        import cv2
        frames = []
        for name, cam in self.live:
            ok, _, img = self.drone.get_image(cam)
            if ok and img is not None:
                self._check_black(img)
                img = cv2.resize(img, (int(img.shape[1] * 360 / img.shape[0]), 360))
                cv2.putText(img, name, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
                frames.append(img)
        if frames:
            view = cv2.hconcat(frames)
            cv2.putText(view, self.overlay, (10, view.shape[0] - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.imshow("QDrone 2 cameras", view)
            cv2.waitKey(1)

    def close_live(self):
        if self.live:
            import cv2
            cv2.destroyAllWindows()

    def start(self, x, y):
        self.drone.set_transform_and_dynamics(location=[x, y, 0], rotation=[0, 0, 0], enableDynamics=True)
        self.drone.possess(self.camera)

    def step(self, v_body, dt):
        out = self.drone.set_velocity_and_request_state(motorsEnabled=True, velocity=list(map(float, v_body)),
                                                        orientation=[0, 0, 0])
        status, loc, ori, _, vel, _, collision = out[:7]
        return np.array(loc, float), float(ori[2]), np.array(vel, float), bool(collision)

    def stop(self):
        self.drone.set_velocity_and_request_state(motorsEnabled=False, velocity=[0, 0, 0], orientation=[0, 0, 0])


# --------------------------------------------------------------------------- controller

def turn_at(pts, k):
    if k <= 0 or k >= len(pts) - 1:
        return math.pi
    a, b, c = pts[k - 1], pts[k], pts[k + 1]
    u = (b[0] - a[0], b[1] - a[1])
    w = (c[0] - b[0], c[1] - b[1])
    nu, nw = math.hypot(*u), math.hypot(*w)
    if nu < 1e-9 or nw < 1e-9:
        return math.pi
    return math.acos(max(-1.0, min(1.0, (u[0] * w[0] + u[1] * w[1]) / (nu * nw))))


class PID:
    """Position controller: velocity command from position error, with anti-windup.

    The integral only runs close to the point (|e| < i_zone), while the drone is nearly still (|v| < v_int)
    and while the command is not capped, so it learns the steady push of the wind without winding up
    during the approach. It is kept from one waypoint to the next, since the wind is too.
    Gains tuned on the stand-in drone (step response with and without a 0.4 m/s side wind)."""

    def __init__(self, kp=2.0, ki=1.0, kd=0.3, i_zone=0.4, v_int=0.3, i_max=1.0):
        self.kp, self.ki, self.kd, self.i_zone, self.v_int, self.i_max = kp, ki, kd, i_zone, v_int, i_max
        self.i = np.zeros(3)

    def reset(self):
        pass

    def __call__(self, err, v, dt, v_max):
        u = self.kp * err - self.kd * v + self.ki * self.i
        n = float(np.linalg.norm(u))
        if n > v_max:
            u *= v_max / n
        elif self.ki and np.linalg.norm(err) < self.i_zone and np.linalg.norm(v) < self.v_int:
            self.i = np.clip(self.i + err * dt, -self.i_max, self.i_max)
        return u


def make_controller(kind):
    return PID() if kind == "pid" else PID(ki=0.0, kd=0.0)


LANDED_Z = 0.2   # m: a drone this low and no longer sinking has landed. QLabs reads a drone resting on its pad
                 # as about 0.1 m up, and it may touch down a few cm off the pad's centre, where it can't move.


class Pilot:
    """Waypoint follower for one flight: take off at the pad, fly the route, stop and hover at new hexagon centres,
    land at the pad."""

    def __init__(self, points, alt, v_max, hover_s, pad=None, controller="pid", stop_all=False, accept=0.08,
                 v_stop=0.1, timeout=120.0, dt=0.05):
        pad = tuple(pad) if pad is not None else tuple(points[0][:2])
        base = tuple(points[0][:2])
        hop = [(base[0], base[1], False, None)] if math.dist(pad, base) > 0.3 else []   # pad -> base first
        route = ([(pad[0], pad[1], False, None)] + hop
                 + [(x, y, h, k) for k, (x, y, h) in enumerate(points[1:-1], start=1)]
                 + hop + [(pad[0], pad[1], False, None)])
        self.targets = [((pad[0], pad[1], alt), True, 0.0)]                      # climb
        for k in range(1, len(route)):
            x, y, hover, _ = route[k]
            stop = stop_all or hover or k == len(route) - 1 or turn_at(route, k) > math.radians(20)
            self.targets.append(((x, y, alt), stop, hover_s if hover else 0.0))
        self.targets.append(((pad[0], pad[1], 0.05), True, 0.0))               # land
        self.point_index = [None] + [route[k][3] for k in range(1, len(route))] + [None]
        self.v_max, self.accept, self.v_stop, self.timeout, self.dt = v_max, accept, v_stop, timeout, dt
        self.ctrl = make_controller(controller)
        self.i, self.hold_until, self.leg_start, self.done, self.failed = 0, None, None, False, False
        self.near_since = None
        self.stats = []              # per stop: settle time (s), largest error while hovering (m), overshoot (m)
        self._hover_err = 0.0
        self._overshoot = 0.0

    @property
    def hovering(self):
        return self.hold_until is not None

    def command(self, p, t, v=None):
        """World-frame velocity command for position p and measured velocity v at time t."""
        v = np.zeros(3) if v is None else np.asarray(v, float)
        while not self.done:
            if self.leg_start is None:
                self.leg_start = t
            target, stop, hover = self.targets[self.i]
            err = np.array(target) - p
            d = float(np.linalg.norm(err))
            if self.i == len(self.targets) - 1 and p[2] < LANDED_Z and abs(float(v[2])) < 0.05 \
                    and math.hypot(err[0], err[1]) < 0.5:
                self._next(t)                                                   # on the ground by its pad: landed
                continue                                                        # (it can't slide sideways there)
            if self.hold_until is not None:                                     # hold the point for the photo
                self._hover_err = max(self._hover_err, d)
                if t < self.hold_until:
                    return self.ctrl(err, v, self.dt, self.v_max)
                self.stats.append((self.settle, self._hover_err, self._overshoot))
                self.hold_until = None
                self._next(t)
                continue
            if not stop:
                if d < 3 * self.accept:
                    self._next(t)
                    continue
                return err / d * self.v_max
            if d < 0.25:
                if self.near_since is None:
                    self.near_since = t
                if self.i > 0:                                                  # distance past the point
                    prev = np.array(self.targets[self.i - 1][0])
                    u = np.array(target) - prev
                    if np.linalg.norm(u) > 1e-6:
                        self._overshoot = max(self._overshoot, float(-(err @ u) / np.linalg.norm(u)))
            if d < self.accept and float(np.linalg.norm(v[:2])) < self.v_stop:
                self.settle = t - (self.near_since if self.near_since is not None else t)
                if hover > 0:
                    self.hold_until = t + hover
                    self._hover_err = d
                    continue
                self.stats.append((self.settle, 0.0, self._overshoot))
                self._next(t)
                continue
            if t - self.leg_start > self.timeout:
                self.failed = True
                self._next(t)
                continue
            return self.ctrl(err, v, self.dt, self.v_max)
        return np.zeros(3)

    def _next(self, t):
        self.i += 1
        self.leg_start = t
        self.near_since = None
        self._overshoot = 0.0
        self.ctrl.reset()
        if self.i >= len(self.targets):
            self.done = True


def to_body(v_world, yaw):
    c, s = math.cos(-yaw), math.sin(-yaw)
    return [c * v_world[0] - s * v_world[1], s * v_world[0] + c * v_world[1], v_world[2]]


def fly(drone, flight, alt, v_max, hover_s, dt, pad=None, controller="pid", stop_all=False, photo_dir=None,
        start=True, on_step=None):
    """Flies one flight. With photo_dir and a drone that has a camera, takes a photo at every hexagon centre
    as soon as the drone has settled there, and lists them in photo_dir/photos.json."""
    pilot = Pilot(flight["points"], alt, v_max, hover_s, pad=pad, controller=controller, stop_all=stop_all, dt=dt)
    photos = []
    can_shoot = photo_dir is not None and hasattr(drone, "capture")
    if can_shoot:
        os.makedirs(photo_dir, exist_ok=True)
    was_hovering = False
    if start:                                      # put the drone on its pad; False = carry on from where it is
        xy = pad if pad is not None else flight["points"][0][:2]
        drone.start(xy[0], xy[1])
    p, yaw, v, hit = drone.step([0, 0, 0], dt)
    t, log, collisions = 0.0, [], 0
    while not pilot.done:
        tick = time.time()
        p, yaw, v, hit = drone.step(to_body(pilot.command(p, t, v), yaw), dt)
        collisions += int(hit)
        t += dt
        log.append([round(t, 3), *(round(float(q), 3) for q in p), round(float(np.linalg.norm(v[:2])), 3),
                    int(pilot.hovering)])
        if on_step is not None:                    # e.g. a live map: position, time, pilot
            on_step(p, t, pilot)
        if can_shoot and pilot.hovering and not was_hovering:
            k = pilot.point_index[pilot.i]
            node = flight["nodes"][k] if k is not None and "nodes" in flight else None
            target = pilot.targets[pilot.i][0]
            name = f"stop_{len(photos) + 1:03d}_hex_{node}.jpg"
            if drone.capture(os.path.join(photo_dir, name)):
                photos.append({"file": name, "hexagon": node, "t": round(t, 2),
                               "target": [round(float(c), 3) for c in target],
                               "position": [round(float(c), 3) for c in p]})
        was_hovering = pilot.hovering
        if hasattr(drone, "show_live"):
            drone.overlay = (f"t {t:5.1f} s   alt {p[2]:.2f} m   speed {np.linalg.norm(v[:2]):.2f} m/s   "
                             f"photos {len(photos)}" + ("   HOVER" if pilot.hovering else ""))
            drone.show_live()
        if drone.realtime:
            time.sleep(max(0.0, dt / getattr(drone, "time_scale", 1.0) - (time.time() - tick)))
    drone.stop()
    flown = sum(math.dist(a[1:3], b[1:3]) for a, b in zip(log, log[1:]))
    if can_shoot:
        with open(os.path.join(photo_dir, "photos.json"), "w") as f:
            json.dump(photos, f, indent=1)
    st = np.array(pilot.stats) if pilot.stats else np.zeros((1, 3))
    hov = np.array([s for s in pilot.stats if s[1] > 0]) if any(s[1] > 0 for s in pilot.stats) else np.zeros((1, 3))
    return {"completed": not pilot.failed, "time_s": round(t, 2), "flown_m": round(flown, 2),
            "collisions": collisions, "stops_made": len(pilot.stats),
            "settle_s_mean": round(float(st[:, 0].mean()), 3), "overshoot_m_max": round(float(st[:, 2].max()), 3),
            "hover_error_m_max": round(float(hov[:, 1].max()), 3), "photos": len(photos), "log": log}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", choices=["kinematic", "qlabs", "qlabs-shape"], default="kinematic",
                    help="qlabs: QDrone 2 (needs qvl.qdrone2); qlabs-shape: a drone drawn with basic shapes, any qvl")
    ap.add_argument("--time-scale", type=float, default=1.0, help="qlabs-shape: run this many times faster than real time")
    ap.add_argument("--field", choices=["test_field", "real_field", "both"], default="both")
    ap.add_argument("--flights", type=int, default=0, help="fly only the first N flights (0 = all)")
    ap.add_argument("--scale", type=float, default=0.25, help="metres per field unit (0.25: a hexagon is 1 m across)")
    ap.add_argument("--altitude", type=float, default=1.5)
    ap.add_argument("--speed", type=float, default=1.0, help="top speed, m/s")
    ap.add_argument("--hover", type=float, default=1.0, help="seconds at each hexagon centre")
    ap.add_argument("--markers", action="store_true", help="QLabs: also mark free hexagon centres with green discs "
                    "(the fence and red no-go blocks are always built)")
    ap.add_argument("--camera", choices=["trailing", "overhead", "downward", "front"], default="overhead",
                    help="QLabs view to watch the flight from")
    ap.add_argument("--live", nargs="*", default=[], choices=["downward", "front", "left", "back", "right", "depth"],
                    help="qlabs: show these drone cameras live in a Python window while it flies, e.g. --live downward front")
    ap.add_argument("--photo-size", type=int, nargs=2, default=None, metavar=("W", "H"),
                    help="qlabs: ask QLabs for this camera resolution (even numbers); default keeps QLabs' own")
    ap.add_argument("--photos", choices=["downward", "front", "none"], default="downward",
                    help="qlabs: camera that takes a photo at every hexagon centre (none to turn it off)")
    ap.add_argument("--controller", choices=["pid", "p"], default="pid")
    ap.add_argument("--stop-all", action="store_true", help="also stop at centres it flies past a second time")
    ap.add_argument("--wind", type=float, nargs=2, default=[0.0, 0.0], help="stand-in only: steady wind, m/s (x y)")
    a = ap.parse_args()
    dt = 0.05
    fields = ["test_field", "real_field"] if a.field == "both" else [a.field]
    summary = {}
    for field in fields:
        flights, markers, hex_r = load_missions(field, a.scale)
        if a.flights:
            flights = flights[:a.flights]
        base = flights[0]["points"][0][:2]
        if a.backend == "qlabs":
            drone = QLabsDrone(field, a.scale, a.markers, a.camera, base,
                               photo_camera=None if a.photos == "none" else a.photos, live=a.live,
                               photo_size=a.photo_size)
        elif a.backend == "qlabs-shape":
            drone = QLabsShapeDrone(field, a.scale, a.markers, base, a.wind)
            drone.time_scale = a.time_scale
        else:
            drone = KinematicDrone(wind=a.wind)
        out_dir = os.path.join(HERE, "logs", f"{a.backend}_{field}")
        os.makedirs(out_dir, exist_ok=True)
        rows = []
        for i, fl in enumerate(flights, start=1):
            photo_dir = os.path.join(HERE, "photos", field, f"flight_{i:02d}") if a.backend == "qlabs" and a.photos != "none" else None
            res = fly(drone, fl, a.altitude, a.speed, a.hover, dt, controller=a.controller, stop_all=a.stop_all,
                      photo_dir=photo_dir)
            res.update({k: fl[k] for k in ("planned_length_m", "planned_energy", "stops")})
            res["points"] = fl["points"]
            with open(os.path.join(out_dir, f"flight_{i:02d}.json"), "w") as f:
                json.dump(res, f)
            rows.append({k: res[k] for k in ("completed", "time_s", "flown_m", "collisions", "planned_length_m",
                                             "planned_energy", "stops", "stops_made", "settle_s_mean",
                                             "overshoot_m_max", "hover_error_m_max")})
            print(f"{field} flight {i:2d}: {res['stops']} stops, {res['time_s']:.0f} s, flown {res['flown_m']:.1f} m "
                  f"(planned {fl['planned_length_m']:.1f} m), overshoot {100 * res['overshoot_m_max']:.0f} cm, "
                  f"hover error {100 * res['hover_error_m_max']:.0f} cm, photos {res['photos']}, collisions {res['collisions']}, "
                  f"{'done' if res['completed'] else 'NOT completed'}")
        if a.backend in ("qlabs", "qlabs-shape"):
            if hasattr(drone, "close_live"):
                drone.close_live()
            drone.qlabs.close()
        summary[field] = rows
    with open(os.path.join(HERE, "logs", f"summary_{a.backend}.json"), "w") as f:
        json.dump({"settings": vars(a), "fields": summary}, f, indent=1)


if __name__ == "__main__":
    main()
