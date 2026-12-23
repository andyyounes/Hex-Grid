"""
Case 11: export the planned flights as drone missions, the first step toward Gazebo.

Every flight from case 4 (lowest-energy tour cut into flights with a 20% battery reserve)
is written as:
  - a QGroundControl plan (.plan, JSON), which ArduPilot SITL + Gazebo and real drones load
  - an ArduPilot waypoint file (.waypoints, "QGC WPL 110" text format)

Field units become metres with --metres-per-unit (default 5, so a hexagon of radius 2 units
is 10 m across the camera footprint). Field coordinates become latitude and longitude
around --origin, the field's bottom-left corner. The default origin is ArduPilot SITL's
standard test location, so the files fly as they are in SITL; set the real field corner
before flying outside a simulator.

Each mission: take off at the base, follow the planned route (which goes around no-go
zones), hover --hover seconds at each hexagon centre on its first visit (the photo),
return to the base and land.

Run from the repository root:
  python cases/11_mission_export/export_missions.py [--origin LAT LON] [--metres-per-unit 5]
                                                    [--altitude 20] [--hover 2]
"""
import argparse
import json
import math
import os

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
HERE = os.path.dirname(os.path.abspath(__file__))
SITL_HOME = (-35.363261, 149.165230)      # ArduPilot SITL default home
EARTH = 6378137.0                          # WGS-84 equatorial radius in metres


def to_latlon(x, y, origin, mpu):
    """Local east/north offsets (metres) to latitude and longitude (flat-earth, fine for a field)."""
    lat0, lon0 = origin
    north, east = y * mpu, x * mpu
    lat = lat0 + math.degrees(north / EARTH)
    lon = lon0 + math.degrees(east / (EARTH * math.cos(math.radians(lat0))))
    return round(lat, 7), round(lon, 7)


def mission_items(points, holds, alt):
    """MAVLink commands: 22 takeoff, 16 waypoint (param1 = hold seconds), 20 return to launch."""
    items = [(22, 0, points[0], alt)]
    items += [(16, h, p, alt) for p, h in zip(points[1:-1], holds[1:-1])]
    items.append((20, 0, points[-1], 0))
    return items


def write_plan(path, items, home, alt):
    plan = {"fileType": "Plan", "version": 1, "groundStation": "QGroundControl",
            "geoFence": {"circles": [], "polygons": [], "version": 2},
            "rallyPoints": {"points": [], "version": 2},
            "mission": {"cruiseSpeed": 5, "hoverSpeed": 5, "firmwareType": 3, "vehicleType": 2, "version": 2,
                        "plannedHomePosition": [home[0], home[1], 0], "globalPlanAltitudeMode": 1, "items": []}}
    for k, (cmd, p1, (lat, lon), a) in enumerate(items, start=1):
        plan["mission"]["items"].append({
            "type": "SimpleItem", "autoContinue": True, "command": cmd, "doJumpId": k, "frame": 3,
            "params": [p1, 0, 0, None, lat if cmd != 20 else 0, lon if cmd != 20 else 0, a],
            "AMSLAltAboveTerrain": None, "Altitude": a, "AltitudeMode": 1})
    with open(path, "w") as f:
        json.dump(plan, f, indent=1)


def write_waypoints(path, items, home):
    lines = ["QGC WPL 110", f"0\t1\t0\t16\t0\t0\t0\t0\t{home[0]}\t{home[1]}\t0\t1"]
    for k, (cmd, p1, (lat, lon), a) in enumerate(items, start=1):
        if cmd == 20:
            lat = lon = 0
        lines.append(f"{k}\t0\t3\t{cmd}\t{p1}\t0\t0\t0\t{lat}\t{lon}\t{a}\t1")
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--origin", nargs=2, type=float, default=SITL_HOME, metavar=("LAT", "LON"))
    ap.add_argument("--metres-per-unit", type=float, default=5.0)
    ap.add_argument("--altitude", type=float, default=20.0)
    ap.add_argument("--hover", type=float, default=2.0)
    a = ap.parse_args()
    summary = {}
    for label, case in (("test_field", "01_test_field"), ("real_field", "02_real_field")):
        with open(os.path.join(ROOT, "cases", case, "results.json")) as f:
            d = json.load(f)
        x, y = d["nodes"]["x"], d["nodes"]["y"]
        flights = d["results"]["emergency"]["flights_reserve_20"]
        out_dir = os.path.join(HERE, label)
        os.makedirs(out_dir, exist_ok=True)
        base = flights[0]["route"][0]
        home = to_latlon(x[base], y[base], a.origin, a.metres_per_unit)
        rows = []
        for i, fl in enumerate(flights, start=1):
            # follow the flown route (it goes around no-go zones); hover only at the first
            # visit of each stop, and fly straight through hexagons it only passes over
            route = list(fl["route"])
            if route[-1] != route[0]:
                route.append(route[0])
            todo = set(fl["order"][1:])
            holds = []
            for n in route:
                holds.append(a.hover if n in todo else 0)
                todo.discard(n)
            pts = [to_latlon(x[n], y[n], a.origin, a.metres_per_unit) for n in route]
            items = mission_items(pts, holds, a.altitude)
            stem = os.path.join(out_dir, f"flight_{i:02d}")
            write_plan(stem + ".plan", items, home, a.altitude)
            write_waypoints(stem + ".waypoints", items, home)
            rows.append({"flight": i, "stops": len(fl["order"]) - 1,
                         "length_m": round(fl["length"] * a.metres_per_unit, 1)})
        summary[label] = {"home": home, "flights": rows}
        print(f"{label}: {len(rows)} flights written to {os.path.relpath(out_dir, ROOT)}, home {home}")
    with open(os.path.join(HERE, "missions.json"), "w") as f:
        json.dump({"origin": list(a.origin), "metres_per_unit": a.metres_per_unit, "altitude_m": a.altitude,
                   "hover_s": a.hover, "fields": summary}, f, indent=1)


if __name__ == "__main__":
    main()
