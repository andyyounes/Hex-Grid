"""
Flies case 11's missions in ArduPilot SITL + Gazebo, one after the other, and logs time, distance and battery.

Start Gazebo with this case's world and ArduPilot SITL first (see README.md), then:
  python cases/21_gazebo/fly_missions.py --field test_field [--connect udp:127.0.0.1:14550] [--flights 1 2]

For each flight it uploads the waypoint file, arms, switches to AUTO, waits until the drone has landed and
disarmed, then writes cases/21_gazebo/<field>_flights.json: time in the air, distance flown (from the GPS
track), battery used (mAh and %), and the highest point. The gimbal points the camera straight down.
Needs pymavlink (pip install pymavlink).
"""
import argparse
import glob
import json
import math
import os
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))


def read_waypoints(path):
    items = []
    for line in open(path).read().splitlines()[1:]:
        c = line.split("\t")
        items.append({"seq": int(c[0]), "frame": int(c[2]), "command": int(c[3]), "params": [float(v) for v in c[4:8]],
                      "lat": float(c[8]), "lon": float(c[9]), "alt": float(c[10])})
    return items


def upload(m, items):
    from pymavlink import mavutil
    m.mav.mission_clear_all_send(m.target_system, m.target_component)
    m.mav.mission_count_send(m.target_system, m.target_component, len(items))
    sent = set()
    while len(sent) < len(items):
        req = m.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST"], blocking=True, timeout=10)
        if req is None:
            raise RuntimeError("the autopilot stopped asking for mission items")
        it = items[req.seq]
        p = it["params"]
        m.mav.mission_item_int_send(m.target_system, m.target_component, it["seq"], it["frame"], it["command"],
                                    1 if it["seq"] == 0 else 0, 1, p[0], p[1], p[2], p[3],
                                    int(it["lat"] * 1e7), int(it["lon"] * 1e7), it["alt"],
                                    mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
        sent.add(req.seq)
    ack = m.recv_match(type="MISSION_ACK", blocking=True, timeout=10)
    if ack is None or ack.type != 0:
        raise RuntimeError(f"mission not accepted: {ack}")


def fly(m, items, timeout_s):
    from pymavlink import mavutil
    m.set_mode("GUIDED")
    m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
                            0, -90, 0, 0, 0, 0, 0, mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING)
    m.arducopter_arm()
    m.motors_armed_wait()
    m.set_mode("AUTO")
    m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_MISSION_START,
                            0, 0, 0, 0, 0, 0, 0, 0)
    t0, last, dist, top = time.time(), None, 0.0, 0.0
    first_batt = last_batt = None
    while time.time() - t0 < timeout_s:
        msg = m.recv_match(type=["GLOBAL_POSITION_INT", "BATTERY_STATUS", "HEARTBEAT"], blocking=True, timeout=5)
        if msg is None:
            continue
        kind = msg.get_type()
        if kind == "GLOBAL_POSITION_INT":
            p = (msg.lat / 1e7, msg.lon / 1e7)
            top = max(top, msg.relative_alt / 1000)
            if last is not None:
                dn = math.radians(p[0] - last[0]) * 6378137.0
                de = math.radians(p[1] - last[1]) * 6378137.0 * math.cos(math.radians(p[0]))
                dist += math.hypot(dn, de)
            last = p
        elif kind == "BATTERY_STATUS":
            last_batt = (msg.current_consumed, msg.battery_remaining)
            first_batt = first_batt or last_batt
        elif kind == "HEARTBEAT" and time.time() - t0 > 10:
            if not msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                break
    out = {"seconds": round(time.time() - t0, 1), "distance_m": round(dist, 1), "highest_m": round(top, 1)}
    if first_batt and last_batt:
        out.update({"battery_mah": last_batt[0] - first_batt[0], "battery_percent": first_batt[1] - last_batt[1],
                    "battery_left_percent": last_batt[1]})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--field", default="test_field", choices=["test_field", "real_field"])
    ap.add_argument("--connect", default="udp:127.0.0.1:14550")
    ap.add_argument("--flights", type=int, nargs="*", help="flight numbers to fly (default: all)")
    ap.add_argument("--timeout", type=float, default=1800, help="seconds per flight before giving up")
    a = ap.parse_args()
    from pymavlink import mavutil
    m = mavutil.mavlink_connection(a.connect)
    m.wait_heartbeat()
    print(f"connected to system {m.target_system}")
    files = sorted(glob.glob(os.path.join(ROOT, "cases", "11_mission_export", a.field, "flight_*.waypoints")))
    if a.flights:
        files = [f for f in files if int(os.path.basename(f)[7:9]) in a.flights]
    log = []
    for path in files:
        name = os.path.basename(path)
        print(f"{name}: uploading", flush=True)
        upload(m, read_waypoints(path))
        res = fly(m, read_waypoints(path), a.timeout)
        res["flight"] = name
        log.append(res)
        print(f"{name}: {res}", flush=True)
        with open(os.path.join(HERE, f"{a.field}_flights.json"), "w") as f:
            json.dump(log, f, indent=1)
        time.sleep(5)


if __name__ == "__main__":
    main()
