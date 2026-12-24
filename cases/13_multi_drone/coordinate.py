"""
Case 13: several QDrones fly the planned flights at the same time.

Every route is known before take-off, so coordination is planned offline (prioritized planning):
  1. Share the flights among K drones, longest flight first to the drone that is free earliest (LPT).
  2. Give each drone its own landing pad on a ring around the base.
  3. Predict every flight's trajectory with the controller of case 12.
  4. Drone by drone, in priority order, start each flight at the earliest time at which it never comes
     within the safety distance of any drone already scheduled (flying or parked on its pad).

Three strategies are compared for K = 1..4:
  none     pads, everyone at the same height, no delays
  delays   pads, same height, departure delays from step 4
  layers   pads, drone k flies at its own height h0 + k * dh, then step 4 for what is left (climb and descent)

Then the whole fleet is flown together in lockstep (stand-in drones or QDrone 2s in QLabs), with an online
safety hold: a drone holds still when its next step would bring it within the safety distance of a
higher-priority drone.

Run from the repository root:
  python cases/13_multi_drone/coordinate.py                       # plan and fly with stand-in drones
  python cases/13_multi_drone/coordinate.py --backend qlabs --field test_field --drones 3 --strategy layers
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "cases", "12_qdrone_sim"))
import qdrone_missions as qm  # noqa: E402

DT = 0.05          # control step, s
GRID = 0.2         # time step for conflict checks, s
D_SAFE = 1.0       # horizontal safety distance, m
H_SAFE = 0.8       # vertical safety distance, m
SWAP = 30.0        # battery swap on the pad between flights, s
PAD_RING = 1.5     # pad ring radius around the base, m
ALT0, DALT = 1.5, 1.0


def pads_for(base, k):
    if k == 1:
        return [tuple(base)]
    ring = max(PAD_RING, 1.4 * k / (2 * math.pi))          # pads stay at least 1.4 m apart with many drones
    return [(base[0] + ring * math.cos(2 * math.pi * i / k + math.pi / 4),
             base[1] + ring * math.sin(2 * math.pi * i / k + math.pi / 4)) for i in range(k)]


def predict(flight, pad, alt, speed, hover):
    """Trajectory of one flight flown alone by the stand-in drone, sampled every GRID seconds from take-off."""
    res = qm.fly(qm.KinematicDrone(), flight, alt, speed, hover, DT, pad=pad)
    log = np.array(res["log"])
    t = np.arange(0, log[-1, 0] + GRID / 2, GRID)
    xyz = np.stack([np.interp(t, log[:, 0], log[:, c]) for c in (1, 2, 3)], axis=1)
    xyz[0] = [pad[0], pad[1], 0.0]
    return xyz


def lpt(durations, k):
    load, who = [0.0] * k, [[] for _ in range(k)]
    for f in sorted(range(len(durations)), key=lambda i: -durations[i]):
        j = int(np.argmin(load))
        who[j].append(f)
        load[j] += durations[f] + SWAP
    return [sorted(w) for w in who]


def conflicts(a, b):
    """Boolean per sample: drones too close."""
    dh = np.hypot(a[:, 0] - b[:, 0], a[:, 1] - b[:, 1])
    return (dh < D_SAFE) & (np.abs(a[:, 2] - b[:, 2]) < H_SAFE)


def schedule(trajs, assign, pads, strategy, horizon):
    """trajs[d][f]: predicted trajectory of flight f flown by drone d. Returns start times and timelines."""
    n = int(horizon / GRID)
    timeline = []                                           # per scheduled drone: positions over the horizon
    starts = []
    for d, flights in enumerate(assign):
        line = np.tile([pads[d][0], pads[d][1], 0.0], (n, 1))
        clock, st = 0, []
        for f in flights:
            tr = trajs[d][f]
            s = clock
            if strategy != "none":
                while True:
                    seg = slice(s, s + len(tr))
                    bad = [conflicts(tr, other[seg]) for other in timeline]
                    if not any(b.any() for b in bad):
                        break
                    s += int(1.0 / GRID)                    # try one second later
            line[s:s + len(tr)] = tr
            st.append(s * GRID)
            clock = s + len(tr) + int(SWAP / GRID)
        timeline.append(line)
        starts.append(st)
    return starts, np.array(timeline)


def measure(timeline):
    k, n, _ = timeline.shape
    conflict_samples, events, min_sep = 0, 0, float("inf")
    for i in range(k):
        for j in range(i + 1, k):
            a, b = timeline[i], timeline[j]
            airborne = (a[:, 2] > 0.1) | (b[:, 2] > 0.1)
            c = conflicts(a, b) & airborne
            conflict_samples += int(c.sum())
            events += int(np.sum(np.diff(c.astype(int)) == 1) + int(c[0]))
            d3 = np.linalg.norm(a - b, axis=1)[airborne]
            if len(d3):
                min_sep = min(min_sep, float(d3.min()))
    return conflict_samples * GRID, events, min_sep


def plan(field, k, strategy, speed, hover, scale, cache):
    flights, _, _ = qm.load_missions(field, scale)
    base = flights[0]["points"][0][:2]
    pads = pads_for(base, k)
    alts = [ALT0 + (DALT * d if strategy == "layers" else 0.0) for d in range(k)]
    key = lambda d, f: (field, round(pads[d][0], 3), round(pads[d][1], 3), alts[d], f)
    for d in range(k):
        for f in range(len(flights)):
            if key(d, f) not in cache:
                cache[key(d, f)] = predict(flights[f], pads[d], alts[d], speed, hover)
    trajs = [[cache[key(d, f)] for f in range(len(flights))] for d in range(k)]
    durations = [len(trajs[0][f]) * GRID for f in range(len(flights))]
    assign = lpt(durations, k)
    horizon = (sum(durations) + SWAP * len(flights)) * 1.5 + 600
    starts, timeline = schedule(trajs, assign, pads, strategy, horizon)
    ends = [s[-1] + len(trajs[d][assign[d][-1]]) * GRID if s else 0 for d, s in enumerate(starts)]
    nominal = [sum(len(trajs[d][f]) * GRID + SWAP for f in a) - SWAP if a else 0 for d, a in enumerate(assign)]
    makespan = max(ends)
    conflict_s, events, min_sep = measure(timeline)
    return {"field": field, "drones": k, "strategy": strategy, "makespan_s": round(makespan, 1),
            "delay_s": round(sum(e - n for e, n in zip(ends, nominal)), 1), "conflict_s": round(conflict_s, 1),
            "conflicts": events, "min_separation_m": round(min_sep, 2) if math.isfinite(min_sep) else None,
            "assign": assign, "starts": starts, "pads": pads, "alts": alts}


# --------------------------------------------------------------------------- flying the fleet together

class QLabsFleet:
    """K QDrone 2s in one QLabs scene."""
    realtime = True

    def __init__(self, field, scale, pads, camera="overhead"):
        from qvl.qlabs import QuanserInteractiveLabs
        from qvl.qdrone2 import QLabsQDrone2
        import field_scene
        self.qlabs = QuanserInteractiveLabs()
        if not self.qlabs.open("localhost"):
            raise SystemExit("Could not connect to QLabs. Open QLabs and the QDrone 2 Plane workspace first.")
        self.qlabs.destroy_all_spawned_actors()
        field_scene.build_scene(self.qlabs, field, scale, pads=pads)
        self.drones = []
        for i, (x, y) in enumerate(pads):
            dr = QLabsQDrone2(self.qlabs)
            dr.spawn_id(actorNumber=i, location=[x, y, 0], rotation=[0, 0, 0], waitForConfirmation=True)
            self.drones.append(dr)
        self.drones[0].possess({"overhead": dr.VIEWPOINT_OVERHEAD, "trailing": dr.VIEWPOINT_TRAILING}[camera])

    def step(self, i, v_body, motors=True):
        out = self.drones[i].set_velocity_and_request_state(motorsEnabled=motors, velocity=list(map(float, v_body)),
                                                            orientation=[0, 0, 0])
        _, loc, ori, _, vel, _, hit = out[:7]
        return np.array(loc, float), float(ori[2]), np.array(vel, float), bool(hit)

    def close(self):
        self.qlabs.close()


class QLabsShapeFleet:
    """K stand-in drones drawn live in QLabs with basic shapes, for qvl versions without the QDrone 2 library."""
    realtime = True

    def __init__(self, field, scale, pads, time_scale=1.0):
        from qvl.qlabs import QuanserInteractiveLabs
        import field_scene
        self.qlabs = QuanserInteractiveLabs()
        if not self.qlabs.open("localhost"):
            raise SystemExit("Could not connect to QLabs. Open QLabs and an open workspace (such as the plane) first.")
        self.qlabs.destroy_all_spawned_actors()
        field_scene.build_scene(self.qlabs, field, scale, pads=pads)
        qm.overview_camera(self.qlabs, field, scale)
        self.drones = [qm.QLabsShapeDrone(base=pad, qlabs=self.qlabs, index=i) for i, pad in enumerate(pads)]
        for d, (x, y) in zip(self.drones, pads):
            d.start(x, y)
        self.time_scale = time_scale

    def step(self, i, v_body, motors=True):
        d = self.drones[i]
        if not motors:
            d.v[:] = 0
            d.p[2] = 0.0
            return d.p.copy(), 0.0, np.zeros(3), False
        return d.step(v_body, DT)

    def close(self):
        self.qlabs.close()


class KinematicFleet:
    realtime = False

    def __init__(self, pads):
        self.drones = []
        for x, y in pads:
            d = qm.KinematicDrone()
            d.start(x, y)
            self.drones.append(d)

    def step(self, i, v_body, motors=True):
        if not motors:                                        # parked on its pad
            self.drones[i].v[:] = 0
            self.drones[i].p[2] = 0.0
            return self.drones[i].p.copy(), 0.0, np.zeros(3), False
        return self.drones[i].step(v_body, DT)

    def close(self):
        pass


def fly_fleet(fleet, field, sched, speed, hover, scale, hold=True):
    flights, _, _ = qm.load_missions(field, scale)
    k = len(sched["assign"])
    queue = [list(zip(sched["starts"][d], sched["assign"][d])) for d in range(k)]
    pos = [np.array([*sched["pads"][d], 0.0]) for d in range(k)]
    yaw = [0.0] * k
    vel = [np.zeros(3) for _ in range(k)]
    pilot = [None] * k
    t, log, holds, hits, min_sep = 0.0, [], 0, 0, float("inf")
    while any(queue) or any(p is not None for p in pilot):
        tick = time.time()
        for d in range(k):
            if pilot[d] is None and queue[d] and t >= queue[d][0][0]:
                _, f = queue[d].pop(0)
                pilot[d] = qm.Pilot(flights[f]["points"], sched["alts"][d], speed, hover, pad=sched["pads"][d], dt=DT)
            if pilot[d] is None:
                pos[d], yaw[d], vel[d], _ = fleet.step(d, [0, 0, 0], motors=False)
                continue
            v = pilot[d].command(pos[d], t, vel[d])
            if hold:
                nxt = pos[d] + v * DT
                for e in range(d):                                             # higher-priority drones
                    if pos[e][2] > 0.1 or nxt[2] > 0.1:
                        if math.hypot(*(nxt[:2] - pos[e][:2])) < D_SAFE and abs(nxt[2] - pos[e][2]) < H_SAFE:
                            v = np.zeros(3)
                            holds += 1
                            break
            pos[d], yaw[d], vel[d], hit = fleet.step(d, qm.to_body(v, yaw[d]))
            hits += int(hit)
            if pilot[d].done:
                pilot[d] = None
        for i in range(k):
            for j in range(i + 1, k):
                if pos[i][2] > 0.1 or pos[j][2] > 0.1:
                    min_sep = min(min_sep, float(np.linalg.norm(pos[i] - pos[j])))
        if int(round(t / DT)) % 4 == 0:
            log.append([round(t, 2)] + [round(float(c), 3) for p in pos for c in p])
        t += DT
        if fleet.realtime:
            time.sleep(max(0.0, DT / getattr(fleet, "time_scale", 1.0) - (time.time() - tick)))
    fleet.close()
    return {"time_s": round(t, 1), "hold_s": round(holds * DT, 1), "collisions": hits,
            "min_separation_m": round(min_sep, 2) if math.isfinite(min_sep) else None, "log": log}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", choices=["kinematic", "qlabs", "qlabs-shape"], default="kinematic",
                    help="qlabs: QDrone 2s (needs qvl.qdrone2); qlabs-shape: drones drawn with basic shapes, any qvl")
    ap.add_argument("--time-scale", type=float, default=1.0, help="qlabs-shape: run this many times faster than real time")
    ap.add_argument("--field", choices=["test_field", "real_field", "both"], default="both")
    ap.add_argument("--drones", type=int, default=0, help="fly this many drones (0: compare 1 to 4, then fly 3)")
    ap.add_argument("--strategy", choices=["none", "delays", "layers"], default="layers")
    ap.add_argument("--scale", type=float, default=0.25)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--hover", type=float, default=1.0)
    ap.add_argument("--camera", choices=["trailing", "overhead"], default="overhead")
    a = ap.parse_args()
    fields = ["test_field", "real_field"] if a.field == "both" else [a.field]
    cache, table = {}, []
    for field in fields:
        counts = [a.drones] if a.drones else [1, 2, 3, 4]
        for k in counts:
            for strat in (["none", "delays", "layers"] if k > 1 else ["none"]):
                if a.drones and strat != a.strategy and k > 1:
                    continue
                r = plan(field, k, strat, a.speed, a.hover, a.scale, cache)
                table.append(r)
                print(f"{field} {k} drones {strat:7s}: {r['makespan_s'] / 60:5.1f} min, delays {r['delay_s']:6.1f} s, "
                      f"conflicts {r['conflicts']:3d} ({r['conflict_s']:.1f} s), min separation {r['min_separation_m']} m")
    os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
    if not a.drones:
        with open(os.path.join(HERE, "results.json"), "w") as f:
            json.dump({"settings": vars(a) | {"d_safe": D_SAFE, "h_safe": H_SAFE, "swap_s": SWAP,
                                              "pad_ring_m": PAD_RING, "alt0": ALT0, "dalt": DALT},
                       "plans": table}, f, indent=1)
    k_fly = a.drones or 3
    for field in fields:
        sched = next(r for r in table if r["field"] == field and r["drones"] == k_fly
                     and (r["strategy"] == a.strategy or k_fly == 1))
        if a.backend == "qlabs":
            fleet = QLabsFleet(field, a.scale, sched["pads"], a.camera)
        elif a.backend == "qlabs-shape":
            fleet = QLabsShapeFleet(field, a.scale, sched["pads"], a.time_scale)
        else:
            fleet = KinematicFleet(sched["pads"])
        res = fly_fleet(fleet, field, sched, a.speed, a.hover, a.scale)
        res.update({k: sched[k] for k in ("drones", "strategy", "pads", "alts", "assign", "starts", "makespan_s")})
        with open(os.path.join(HERE, "logs", f"{a.backend}_{field}_{k_fly}_{sched['strategy']}.json"), "w") as f:
            json.dump(res, f)
        print(f"flown together ({a.backend}, {field}, {k_fly} drones, {sched['strategy']}): {res['time_s'] / 60:.1f} min, "
              f"safety holds {res['hold_s']} s, min separation {res['min_separation_m']} m, collisions {res['collisions']}")


if __name__ == "__main__":
    main()
