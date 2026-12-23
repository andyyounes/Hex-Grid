"""
Case 12: fly the planned missions with a Quanser QDrone 2 in Quanser Interactive Labs (QLabs).

Every flight from case 4 (lowest-energy tour cut into flights with a 20% battery reserve)
is flown waypoint by waypoint: take off at the base, follow the planned route (which goes
around no-go zones), hover at each hexagon centre on its first visit, return and land.

Two backends share the same controller:
  --backend qlabs      a QDrone 2 in QLabs (open the Plane or Open Warehouse workspace first;
                       needs Quanser's qvl Python library and a QLabs licence)
  --backend kinematic  a simple point-mass drone with speed and acceleration limits, to test the
                       controller and the analysis without QLabs

Controller (both backends): the drone holds yaw at 0, so its body frame lines up with the world
frame. Each step it measures its position p and flies toward the current target w with

    v_cmd = v_max * min(1, |w - p| / r_slow) * (w - p) / |w - p|      (slow down where it must stop or turn)
    v_cmd = v_max * (w - p) / |w - p|                                   (pass straight through)

and rotates v_cmd into the body frame with the measured yaw before sending it.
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

import numpy as np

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
        flights.append({"points": pts, "planned_length_m": fl["length"] * scale,
                        "planned_energy": fl["energy"], "stops": len(fl["order"]) - 1})
    markers = [(*to_m(cx, cy), bool(ng)) for cx, cy, ng in zip(cells["x"], cells["y"], cells["nogo"])]
    return flights, markers, d["params"]["radius"] * scale


# --------------------------------------------------------------------------- backends

class KinematicDrone:
    """Point mass with a speed limit and an acceleration limit; perfect sensing."""

    def __init__(self, a_max=1.5):
        self.p = np.zeros(3)
        self.v = np.zeros(3)
        self.yaw = 0.0
        self.a_max = a_max

    def start(self, x, y):
        self.p = np.array([x, y, 0.0])
        self.v = np.zeros(3)

    def step(self, v_body, dt):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        v_world = np.array([c * v_body[0] - s * v_body[1], s * v_body[0] + c * v_body[1], v_body[2]])
        dv = v_world - self.v
        n = np.linalg.norm(dv)
        if n > self.a_max * dt:
            dv *= self.a_max * dt / n
        self.v += dv
        self.p += self.v * dt
        return self.p.copy(), self.yaw, self.v.copy(), False

    def stop(self):
        pass


class QLabsDrone:
    """A QDrone 2 in Quanser Interactive Labs, through Quanser's qvl library."""

    def __init__(self, markers=None, marker_radius=0.2, camera="trailing"):
        from qvl.qlabs import QuanserInteractiveLabs
        from qvl.qdrone2 import QLabsQDrone2
        self.qlabs = QuanserInteractiveLabs()
        if not self.qlabs.open("localhost"):
            raise SystemExit("Could not connect to QLabs. Open QLabs, pick the QDrone 2 Plane or Open Warehouse "
                             "workspace, then run this again.")
        self.qlabs.destroy_all_spawned_actors()
        self.drone = QLabsQDrone2(self.qlabs)
        self.drone.spawn_id(actorNumber=0, location=[0, 0, 0], rotation=[0, 0, 0], waitForConfirmation=True)
        self.camera = {"trailing": self.drone.VIEWPOINT_TRAILING, "overhead": self.drone.VIEWPOINT_OVERHEAD}[camera]
        self.drone.possess(self.camera)
        if markers:
            self._markers(markers, marker_radius)

    def _markers(self, markers, r):
        """Flat discs on the ground at the hexagon centres: green = free, red = no-go."""
        try:
            from qvl.basic_shape import QLabsBasicShape
        except ImportError:
            return
        for k, (x, y, nogo) in enumerate(markers):
            try:
                s = QLabsBasicShape(self.qlabs)
                s.spawn_id(actorNumber=k + 1, location=[x, y, 0.005], rotation=[0, 0, 0],
                           scale=[r, r, 0.01], configuration=QLabsBasicShape.SHAPE_CYLINDER, waitForConfirmation=False)
                s.set_material_properties(color=[0.85, 0.15, 0.15] if nogo else [0.2, 0.7, 0.45], waitForConfirmation=False)
                s.set_enable_collisions(False, waitForConfirmation=False)
            except Exception:
                return

    def start(self, x, y):
        self.drone.set_transform_and_dynamics(location=[x, y, 0], rotation=[0, 0, 0], enableDynamics=True)
        self.drone.possess(self.camera)

    def step(self, v_body, dt):
        out = self.drone.set_velocity_and_request_state(motorsEnabled=True, velocity=list(map(float, v_body)),
                                                        orientation=[0, 0, 0])
        status, loc, ori, _, vel, _, collision = out[:7]
        time.sleep(dt)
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


def fly(drone, flight, alt, v_max, hover_s, dt, r_slow, accept, timeout):
    pts = flight["points"]
    drone.start(pts[0][0], pts[0][1])
    log = []
    t = 0.0
    p, yaw, v, hit = drone.step([0, 0, 0], dt)
    collisions = 0

    def go(target, must_stop):
        nonlocal p, yaw, v, t, hit, collisions
        start_t = t
        while t - start_t < timeout:
            err = np.array(target) - p
            d = np.linalg.norm(err)
            if d < (accept if must_stop else 3 * accept):
                return True
            speed = v_max * (min(1.0, d / r_slow) if must_stop else 1.0)
            v_world = err / d * min(speed, max(0.15, d / dt))
            c, s = math.cos(-yaw), math.sin(-yaw)
            v_body = [c * v_world[0] - s * v_world[1], s * v_world[0] + c * v_world[1], v_world[2]]
            p, yaw, v, hit = drone.step(v_body, dt)
            collisions += int(hit)
            t += dt
            log.append([round(t, 3), *map(lambda q: round(float(q), 3), p), round(float(np.linalg.norm(v[:2])), 3)])
        return False

    ok = go([pts[0][0], pts[0][1], alt], True)                             # take off
    for k in range(1, len(pts)):
        x, y, hover = pts[k]
        must_stop = hover or k == len(pts) - 1 or turn_at(pts, k) > math.radians(20)
        ok &= go([x, y, alt], must_stop)
        if hover:
            end = t + hover_s
            while t < end:                                                  # hold position for the photo
                p, yaw, v, hit = drone.step([0, 0, 0], dt)
                t += dt
                log.append([round(t, 3), *map(lambda q: round(float(q), 3), p), round(float(np.linalg.norm(v[:2])), 3)])
    ok &= go([pts[-1][0], pts[-1][1], 0.05], True)                         # land
    drone.stop()
    flown = sum(math.dist(a[1:3], b[1:3]) for a, b in zip(log, log[1:]))
    return {"completed": bool(ok), "time_s": round(t, 2), "flown_m": round(flown, 2), "collisions": collisions,
            "log": log}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", choices=["kinematic", "qlabs"], default="kinematic")
    ap.add_argument("--field", choices=["test_field", "real_field", "both"], default="both")
    ap.add_argument("--flights", type=int, default=0, help="fly only the first N flights (0 = all)")
    ap.add_argument("--scale", type=float, default=0.25, help="metres per field unit (0.25: a hexagon is 1 m across)")
    ap.add_argument("--altitude", type=float, default=1.5)
    ap.add_argument("--speed", type=float, default=1.0, help="top speed, m/s")
    ap.add_argument("--hover", type=float, default=1.0, help="seconds at each hexagon centre")
    ap.add_argument("--markers", action="store_true", help="QLabs: draw the hexagon centres on the ground")
    ap.add_argument("--camera", choices=["trailing", "overhead"], default="overhead")
    a = ap.parse_args()
    dt = 0.05
    fields = ["test_field", "real_field"] if a.field == "both" else [a.field]
    summary = {}
    for field in fields:
        flights, markers, hex_r = load_missions(field, a.scale)
        if a.flights:
            flights = flights[:a.flights]
        drone = QLabsDrone(markers if a.markers else None, hex_r * 0.25, a.camera) if a.backend == "qlabs" \
            else KinematicDrone()
        out_dir = os.path.join(HERE, "logs", f"{a.backend}_{field}")
        os.makedirs(out_dir, exist_ok=True)
        rows = []
        for i, fl in enumerate(flights, start=1):
            res = fly(drone, fl, a.altitude, a.speed, a.hover, dt, r_slow=max(0.3, a.speed), accept=0.08,
                      timeout=120)
            res.update({k: fl[k] for k in ("planned_length_m", "planned_energy", "stops")})
            res["points"] = fl["points"]
            with open(os.path.join(out_dir, f"flight_{i:02d}.json"), "w") as f:
                json.dump(res, f)
            rows.append({k: res[k] for k in ("completed", "time_s", "flown_m", "collisions", "planned_length_m",
                                             "planned_energy", "stops")})
            print(f"{field} flight {i:2d}: {res['stops']} stops, {res['time_s']:.0f} s, flown {res['flown_m']:.1f} m "
                  f"(planned {fl['planned_length_m']:.1f} m), collisions {res['collisions']}, "
                  f"{'done' if res['completed'] else 'NOT completed'}")
        if a.backend == "qlabs":
            drone.qlabs.close()
        summary[field] = rows
    with open(os.path.join(HERE, "logs", f"summary_{a.backend}.json"), "w") as f:
        json.dump({"settings": vars(a), "fields": summary}, f, indent=1)


if __name__ == "__main__":
    main()
