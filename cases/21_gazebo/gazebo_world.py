"""
Case 21: Gazebo worlds of both fields, for ArduPilot SITL, so the missions of case 11 fly in Gazebo.

The world is the same farm as the QLabs scene of case 12 (fence, trees and lakes on the no-go hexagons,
buildings, the three calibration squares, landing pads), grown from the QLabs size (0.25 m per field unit)
to the size of case 11's missions (5 m per unit, so a hexagon is 20 m across), with real heights: trees up to
12 m, buildings 6 m, a 1.5 m fence. The drones fly at 20 m, above all of it.

The world's origin is the field's bottom-left corner and sits at the same latitude and longitude as case 11's
origin (ArduPilot SITL's default home), east along x and north along y, so the GPS waypoints of case 11 land
on the right hexagons. The drone is ArduPilot's iris_with_gimbal, standing on the base hexagon of flight 1.

Run from the repository root:
  python cases/21_gazebo/gazebo_world.py          writes cases/21_gazebo/worlds/<field>.sdf
Then fly it (see this folder's README):
  gz sim -v4 -r cases/21_gazebo/worlds/test_field.sdf
  sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console
  python cases/21_gazebo/fly_missions.py --field test_field
"""
import argparse
import json
import math
import os
import sys
from xml.sax.saxutils import escape

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "cases", "12_qdrone_sim"))
import field_scene as fs  # noqa: E402

QLABS_SCALE = 0.25
SITL_HOME = (-35.363261, 149.165230)       # the same origin as case 11
CASES = {"test_field": "01_test_field", "real_field": "02_real_field"}


def colour(rgb):
    r, g, b = rgb
    return f"<ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"


def shape(kind, size):
    if kind == "box":
        return f"<box><size>{size[0]:.3f} {size[1]:.3f} {size[2]:.3f}</size></box>"
    if kind == "cylinder":
        return f"<cylinder><radius>{size[0]:.3f}</radius><length>{size[1]:.3f}</length></cylinder>"
    return f"<sphere><radius>{size[0]:.3f}</radius></sphere>"


def model(name, x, y, z, parts, yaw=0.0, collide=True):
    """A static model made of (kind, size, (dx, dy, dz), rgb) parts."""
    links = []
    for i, (kind, size, (dx, dy, dz), rgb) in enumerate(parts):
        geo = shape(kind, size)
        col = f"<collision name='c{i}'><pose>{dx:.3f} {dy:.3f} {dz:.3f} 0 0 0</pose><geometry>{geo}</geometry></collision>" \
            if collide else ""
        links.append(f"<visual name='v{i}'><pose>{dx:.3f} {dy:.3f} {dz:.3f} 0 0 0</pose><geometry>{geo}</geometry>"
                     f"<material>{colour(rgb)}</material></visual>{col}")
    return (f"<model name='{escape(name)}'><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>"
            f"<link name='link'>{''.join(links)}</link></model>")


def world(field, mpu):
    k = mpu / QLABS_SCALE
    with open(os.path.join(ROOT, "cases", CASES[field], "results.json")) as f:
        d = json.load(f)
    half = d["params"]["field_size"] / 2 * mpu              # field centre, from the bottom-left corner
    to_w = lambda x, y: (x * k + half, y * k + half)
    edges, cells, r = fs.field_geometry(field, QLABS_SCALE)
    lake = fs.lake_cells(cells, r)
    rw = r * k
    parts = []
    # fence: a thin wall along each edge
    for i, ((x0, y0), (x1, y1)) in enumerate(edges):
        (a, b), (c, e) = to_w(x0, y0), to_w(x1, y1)
        L = math.hypot(c - a, e - b)
        parts.append(model(f"fence_{i}", (a + c) / 2, (b + e) / 2, 0, [("box", (L, 0.15, 1.5), (0, 0, 0.75), fs.WOOD)],
                           yaw=math.atan2(e - b, c - a)))
    # no-go hexagons: lakes (flat water) and trees (trunk and crown), as in QLabs
    inner = r * math.sqrt(3) / 2 * 0.95
    trng = np.random.default_rng(7)
    for i, (cx, cy, nogo) in enumerate(cells):
        size = inner * trng.uniform(0.82, 1.0)
        if not nogo:
            continue
        x, y = to_w(cx, cy)
        if (cx, cy) in lake:
            parts.append(model(f"lake_{i}", x, y, 0, [("cylinder", (1.05 * rw, 0.05), (0, 0, 0.025), fs.WATER)],
                               collide=False))
        else:
            crown = min(5.0, size * k)
            green = fs.GREENS[i % len(fs.GREENS)]
            parts.append(model(f"tree_{i}", x, y, 0, [("cylinder", (0.4, 4.0), (0, 0, 2.0), (0.35, 0.22, 0.1)),
                                                      ("sphere", (crown,), (0, 0, min(12 - crown, 4 + crown * 0.8)), green)]))
    # buildings, calibration squares and the grass
    for i, (bx, by, bl, bw, yaw) in enumerate(fs.buildings(field, QLABS_SCALE)):
        x, y = to_w(bx, by)
        parts.append(model(f"building_{i}", x, y, 0, [("box", (bl * k, bw * k, 6.0), (0, 0, 3.0), (0.85, 0.82, 0.75)),
                                                     ("box", ((bl + 0.1) * k, (bw + 0.1) * k, 0.3), (0, 0, 6.15), fs.ROOF)],
                           yaw=yaw))
    cal = {"cyan": (0, 1, 1), "magenta": (1, 0, 1), "yellow": (1, 1, 0)}
    for name, (cx, cy) in fs.calibration_points(field, QLABS_SCALE).items():
        x, y = to_w(cx, cy)
        parts.append(model(f"calibration_{name}", x, y, 0, [("box", (0.5 * k, 0.5 * k, 0.05), (0, 0, 0.025), cal[name])],
                           collide=False))
    side = 2 * half
    parts.append(model("grass", half, half, 0, [("box", (side, side, 0.02), (0, 0, 0.005), fs.GRASS)], collide=False))
    # where the drone starts: flight 1's base hexagon (case 11 uses the same base as its home)
    base = d["results"]["emergency"]["flights_reserve_20"][0]["route"][0]
    bx, by = d["nodes"]["x"][base] * mpu, d["nodes"]["y"][base] * mpu
    lat, lon = SITL_HOME
    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="{field}">
    <physics name="1ms" type="ignore"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <scene><ambient>0.8 0.8 0.8 1</ambient><background>0.75 0.85 0.95 1</background><sky></sky></scene>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{lat}</latitude_deg><longitude_deg>{lon}</longitude_deg><elevation>0</elevation><heading_deg>0</heading_deg>
    </spherical_coordinates>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 100 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.3 -0.9</direction></light>
    <model name="ground_plane"><static>true</static><link name="link">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry></collision>
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry>
        <material>{colour((0.55, 0.5, 0.4))}</material></visual></link></model>
    {chr(10).join('    ' + p for p in parts)}
    <include><uri>model://iris_with_gimbal</uri><pose degrees="true">{bx:.3f} {by:.3f} 0.195 0 0 90</pose></include>
  </world>
</sdf>
""", {"models": len(parts), "base_m": [round(bx, 2), round(by, 2)], "size_m": side}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--metres-per-unit", type=float, default=5.0, help="must match case 11's --metres-per-unit")
    a = ap.parse_args()
    out = os.path.join(HERE, "worlds")
    os.makedirs(out, exist_ok=True)
    info = {}
    for field in CASES:
        text, meta = world(field, a.metres_per_unit)
        with open(os.path.join(out, f"{field}.sdf"), "w") as f:
            f.write(text)
        info[field] = meta
        print(f"{field}: {meta['models']} models, {meta['size_m']:.0f} m square, drone starts at {meta['base_m']}")
    with open(os.path.join(HERE, "worlds", "worlds.json"), "w") as f:
        json.dump(info, f, indent=1)


if __name__ == "__main__":
    main()


def preview(field):
    """Top view of the world with case 11's waypoints on it, to check that they line up."""
    import glob
    import xml.etree.ElementTree as ET
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    root = ET.parse(os.path.join(HERE, "worlds", f"{field}.sdf")).getroot().find("world")
    fig, ax = plt.subplots(figsize=(6, 6))
    for m in root.findall("model"):
        name, pose = m.get("name"), m.find("pose")
        if pose is None or name == "grass":
            continue
        x, y = map(float, pose.text.split()[:2])
        kind = name.split("_")[0]
        style = {"tree": ("o", "#2e7d32", 7), "lake": ("o", "#1f4fbf", 9), "building": ("s", "#b22222", 9),
                 "fence": (".", "#8b5a2b", 4), "calibration": ("D", "#cc00cc", 7)}[kind]
        ax.plot(x, y, style[0], color=style[1], ms=style[2])
    EARTH = 6378137.0
    lat0, lon0 = SITL_HOME
    for path in sorted(glob.glob(os.path.join(ROOT, "cases", "11_mission_export", field, "*.waypoints"))):
        pts = []
        for line in open(path).read().splitlines()[2:]:
            c = line.split("\t")
            if c[3] == "16":
                lat, lon = float(c[8]), float(c[9])
                pts.append((math.radians(lon - lon0) * EARTH * math.cos(math.radians(lat0)),
                            math.radians(lat - lat0) * EARTH))
        if pts:
            ax.plot(*zip(*pts), "-", lw=0.7, alpha=0.7)
    ax.set_aspect("equal")
    ax.set_xlabel("east (m)")
    ax.set_ylabel("north (m)")
    ax.set_title(f"Gazebo world ({field}) with case 11's flights", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "worlds", f"{field}_top_view.png"), dpi=120)
    plt.close(fig)


if __name__ == "__main__" and len(sys.argv) == 1:
    for _f in CASES:
        preview(_f)
