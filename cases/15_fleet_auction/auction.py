"""
Case 15: several drones share the on-site plan by auction, and re-auction the work of a drone that drops out.

The story, one field:
  1. The scout drone takes off, climbs above the field, takes the overview photo and hovers while it plans
     (case 14). Its plan, the battery flights, is shared with the other drones by radio.
  2. The drones share out the flights. Three ways are compared:
       zones    the field is cut into one zone per drone, each with the same number of hexagons (a 50/50
                split for two drones). Whole flights are grouped by their direction from the base.
       lpt      a central planner gives the longest flight to the drone that is free first (case 13).
       auction  every drone bids for every open flight with the time at which it would finish it
                (its own free time + the flight's predicted time). The lowest bid in the round wins, one
                flight per round, until all flights are taken. Bids are broadcast, so no central computer
                is needed (sequential greedy auction, the result that CBBA reaches when all drones are in
                radio range: Choi, Brunet and How, 2009).
  3. All drones fly at the same time, each at its own height, with the online safety hold of case 13.
  4. Failure test: one drone has a fault part-way through and returns to its pad. With zones or LPT its
     unfinished hexagons are missed. With the auction the drone broadcasts what it has not done (the rest
     of its current flight and its queued flights) and the others bid for it again (re-auction).

The plan comes from case 14 (out/qlabs/plan_<field>.json if you ran case 14 in QLabs, else out/simulate).

Run from the repository root:
  python cases/15_fleet_auction/auction.py                                     # compare, stand-in drones
  python cases/15_fleet_auction/auction.py --backend qlabs --field test_field --drones 3 --method auction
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
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "cases", "12_qdrone_sim"))
sys.path.insert(0, os.path.join(ROOT, "cases", "13_multi_drone"))
sys.path.insert(0, os.path.join(ROOT, "cases", "14_onsite_planning"))
import qdrone_missions as qm  # noqa: E402
import coordinate as co  # noqa: E402
import plan_onsite as po  # noqa: E402
import field_scene as fs  # noqa: E402

DT = co.DT
SWAP = co.SWAP
BRAKE = 0.5        # extra keep-out distance around a climbing or landing drone: a drone told to stop still
                   # slides about 0.3 m (1 m/s, 1.5 m/s^2 braking, 0.35 s lag)


# --------------------------------------------------------------------------- tasks

def load_plan(field):
    for sub in ("qlabs", "simulate"):
        path = os.path.join(ROOT, "cases", "14_onsite_planning", "out", sub, f"plan_{field}.json")
        if os.path.exists(path):
            with open(path) as f:
                plan = json.load(f)
            plan["source"] = sub
            return plan
    raise SystemExit(f"No case 14 plan for {field}. Run: python cases/14_onsite_planning/plan_onsite.py --field {field}")


def make_tasks(plan):
    tasks = []
    for i, m in enumerate(plan["missions"]):
        pts = [tuple(p) for p in m["points"]]
        tasks.append({"id": i, "name": f"flight {i + 1}", "points": pts, "nodes": list(m["nodes"]), "of": i,
                      "energy": m.get("planned_energy"), "home": m.get("home"),
                      "centres": [tuple(c) for c in m.get("centres", [p[:2] for p in pts])]})
    return tasks


def hexes(task):
    return {task["nodes"][j] for j, p in enumerate(task["points"]) if p[2]}


class Times:
    """Predicted time of a task flown by a drone from its pad at its height (case 12 controller, stand-in drone)."""

    def __init__(self, speed, hover):
        self.speed, self.hover, self.cache = speed, hover, {}

    def __call__(self, task, pad, alt):
        key = (tuple(task["points"]), round(pad[0], 3), round(pad[1], 3), alt)
        if key not in self.cache:
            self.cache[key] = len(co.predict(task, pad, alt, self.speed, self.hover)) * co.GRID
        return self.cache[key]


# --------------------------------------------------------------------------- sharing the flights out

def zones(tasks, k, base, weight=None):
    """Cut the field into k zones of equal work: flights sorted by direction from the base, then cut where the
    running total of work (predicted flight time if given, else hexagons) passes 1/k, 2/k, ..."""
    def angle(t):
        xy = np.array([p[:2] for p in t["points"] if p[2]])
        c = xy.mean(axis=0) - np.array(base)
        return math.atan2(c[1], c[0])
    order = sorted(tasks, key=angle)
    w = {t["id"]: (weight[t["id"]] if weight else len(hexes(t))) for t in tasks}
    total = sum(w.values())
    queues, d, done = [[] for _ in range(k)], 0, 0.0
    for t in order:
        if d < k - 1 and done + w[t["id"]] / 2 >= total * (d + 1) / k:
            d += 1
        queues[d].append(t["id"])
        done += w[t["id"]]
    return queues


def lpt(tasks, k, dur):
    return co.lpt([dur[t["id"]][0] for t in tasks], k)


def auction(open_tasks, drones, free, dur, log=None, round0=0):
    """Sequential greedy auction. free[d]: time at which drone d could start a new flight.
    dur[t][d]: predicted time of task t for drone d. Returns {task: winner} and the number of messages."""
    won, open_ids, messages, rnd = {}, list(open_tasks), 0, round0
    free = dict(free)
    while open_ids:
        rnd += 1
        bids = []
        for d in drones:                                    # each drone sends its best bid to the others
            t_best = min(open_ids, key=lambda t: (free[d] + dur[t][d], t))
            bids.append((free[d] + dur[t_best][d], d, t_best))
            messages += len(drones) - 1
        bid, d, t = min(bids)
        won[t] = d
        open_ids.remove(t)
        free[d] = bid + SWAP
        if log is not None:
            log.append({"round": rnd, "task": t, "winner": d, "finish_s": round(bid, 1),
                        "bids": {int(b[1]): [int(b[2]), round(b[0], 1)] for b in bids}})
    return won, messages, free


# --------------------------------------------------------------------------- live cameras and the scout in QLabs

class PhotoSaver:
    """Saves the downward photo each drone takes at each hexagon centre: photos/<run>/flight_NN/hex_<n>.jpg,
    with photos.json per flight (hexagon, drone, where), a contact sheet and a photo map for the whole run.
    Only drones with a camera (QLabs QDrone 2) take photos; the stand-in drones have none."""

    def __init__(self, fleet, folder):
        drones = getattr(fleet, "drones", None) or []
        self.on = bool(drones) and hasattr(drones[0], "CAMERA_DOWNWARD")
        self.fleet, self.folder, self.shots = fleet, folder, []

    def take(self, d, task, node, xy):
        if not self.on:
            return
        import cv2
        dr = self.fleet.drones[d]
        ok, _, img = dr.get_image(dr.CAMERA_DOWNWARD)
        if not ok or img is None or not img.size:
            return
        sub = f"flight_{task + 1:02d}"
        os.makedirs(os.path.join(self.folder, sub), exist_ok=True)
        name = f"hex_{int(node):04d}.jpg"
        cv2.imwrite(os.path.join(self.folder, sub, name), img)
        self.shots.append({"flight": sub, "file": name, "hexagon": int(node), "drone": d + 1,
                           "target": [round(float(xy[0]), 3), round(float(xy[1]), 3)],
                           "path": os.path.join(self.folder, sub, name)})

    def finish(self, field, scale):
        if not self.shots:
            return None
        for sub in sorted({s["flight"] for s in self.shots}):
            with open(os.path.join(self.folder, sub, "photos.json"), "w") as fh:
                json.dump([{k: v for k, v in s.items() if k != "path"} for s in self.shots if s["flight"] == sub],
                          fh, indent=1)
        try:
            import photo_map as pm
            shots = sorted(self.shots, key=lambda s: (s["flight"], s["file"]))
            pm.contact_sheet(shots, os.path.join(self.folder, "contact_sheet.jpg"))
            self.photo_map(field, scale, shots, os.path.join(self.folder, "photo_map.png"))
        except Exception as e:
            print(f"  photos saved, but the contact sheet or photo map failed: {e}")
        print(f"  {len(self.shots)} photos saved in {self.folder}")
        return self.folder


    @staticmethod
    def photo_map(field, scale, shots, out):
        """Every photo drawn where it was taken, over the real fence (metres)."""
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from PIL import Image
        xy = np.array([s["target"] for s in shots])
        gap = np.sort(np.hypot(*(xy[:, None, :] - xy[None, :, :]).transpose(2, 0, 1)), 1)[:, 1]
        half = 0.45 * float(np.median(gap)) if len(xy) > 1 else 0.4
        fig, ax = plt.subplots(figsize=(9, 9))
        for (p0, p1) in fs.field_geometry(field, scale)[0]:
            ax.plot([p0[0], p1[0]], [p0[1], p1[1]], color="black", lw=2)
        for s in shots:
            img = Image.open(s["path"]).convert("RGB")
            w, h = img.size
            x, y = s["target"]
            ax.imshow(np.asarray(img), extent=[x - half, x + half, y - half * h / w, y + half * h / w], zorder=3)
        ax.set_aspect("equal")
        ax.set_xlim(xy[:, 0].min() - 2, xy[:, 0].max() + 2)
        ax.set_ylim(xy[:, 1].min() - 2, xy[:, 1].max() + 2)
        ax.set_title(f"{field.replace('_', ' ').capitalize()}: {len(shots)} QDrone 2 photos, each where it was taken")
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        fig.tight_layout()
        fig.savefig(out, dpi=130)
        plt.close(fig)


class LiveView:
    """One OpenCV window with every drone's camera side by side, and what each drone is doing."""

    def __init__(self, fleet, camera="downward", every=6):
        self.fleet, self.every, self.tick = fleet, max(1, every), 0
        d = fleet.drones[0]
        self.cam = {"downward": d.CAMERA_DOWNWARD, "front": d.CAMERA_RGB}[camera]
        self.status = [""] * len(fleet.drones)

    def show(self, force=False):
        self.tick += 1
        if self.tick % self.every and not force:
            return
        import cv2
        frames = []
        for i, dr in enumerate(self.fleet.drones):
            ok, _, img = dr.get_image(self.cam)
            if not ok or img is None or not img.size:
                continue
            hgt = 300 if len(self.fleet.drones) <= 4 else 180         # smaller tiles with many drones
            img = cv2.resize(img, (int(img.shape[1] * hgt / img.shape[0]), hgt))
            cv2.putText(img, f"drone {i + 1}", (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
            cv2.putText(img, self.status[i], (10, hgt - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
            frames.append(img)
        if frames:
            rows = [cv2.hconcat(frames[i:i + 4]) for i in range(0, len(frames), 4)]
            if len(rows) > 1 and rows[-1].shape[1] < rows[0].shape[1]:   # pad the last row to the same width
                pad = np.zeros((rows[-1].shape[0], rows[0].shape[1] - rows[-1].shape[1], 3), np.uint8)
                rows[-1] = cv2.hconcat([rows[-1], pad])
            cv2.imshow("Drone cameras", cv2.vconcat(rows))
            cv2.waitKey(1)

    def close(self):
        import cv2
        cv2.destroyAllWindows()


class Scout:
    """Drone 1 of a QLabs fleet, shaped like the case 14 drone so case 14's survey code can fly it."""
    realtime = True

    def __init__(self, fleet, live=None):
        self.fleet, self.live, self.drone, self._overlay = fleet, live, fleet.drones[0], ""

    @property
    def overlay(self):
        return self._overlay

    @overlay.setter
    def overlay(self, text):
        self._overlay = text
        if self.live:
            self.live.status[0] = text.replace("survey: ", "")

    def step(self, v_body, dt):
        return self.fleet.step(0, v_body)

    def show_live(self):
        if self.live:
            self.live.show()


def spread_pads(field, scale, k, frac=0.5):
    """Pads on a wide ring, one in each drone's part of the field: half way from the middle to the fence."""
    edges, _, _ = fs.field_geometry(field, scale)
    to_fence = []
    for (x0, y0), (x1, y1) in edges:
        dx, dy = x1 - x0, y1 - y0
        t = max(0.0, min(1.0, (-x0 * dx - y0 * dy) / max(1e-9, dx * dx + dy * dy)))
        to_fence.append(math.hypot(x0 + t * dx, y0 + t * dy))
    ring = frac * min(to_fence)
    return [(ring * math.cos(2 * math.pi * i / k + math.pi / 4), ring * math.sin(2 * math.pi * i / k + math.pi / 4))
            for i in range(k)]


def onsite_plan(fleet, field, scale, pads, out_dir, live=None, budget=250, battery=250.0, show_plan=True,
                homes=False):
    """The scout climbs until its downward camera sees the whole field, takes the overview photo, hovers
    there while it segments the photo and plans (case 14), then flies to above its pad at survey height."""
    import threading
    scout = Scout(fleet, live)
    calib = fs.calibration_points(field, scale)
    img, h, state = po.drone_overview(scout, field, scale, save_dir=os.path.join(out_dir, "survey_test_photos"))
    survey = "drone"
    if img is None:
        print("the scout could not see the whole field; using the camera above the field instead")
        img, h = po.qlabs_overview(fleet.qlabs, field, scale)
        survey = "camera"
        state = state or scout.step([0, 0, 0], DT)
    print(f"overview photo taken by the {survey} from {h:.1f} m; planning while the scout hovers ...")
    scout.overlay = "planning"
    t0, box = time.perf_counter(), {}

    import plan_view
    view = plan_view.PlanView(show=show_plan, save_dir=os.path.join(out_dir, "charts"), prefix=f"{field}_")
    po.PLAN_VIEW.append(view)

    def work():
        try:
            box["inp"] = i_ = po.build_planner_inputs(img, calib, scale, camera_alt=h)
            view.field(i_["mask"], i_["fence_x"], i_["fence_y"], i_["field_size"])
            near = ((np.mean([q[0] for q in pads]) - i_["origin"][0]) / scale,       # base next to the pads
                    (np.mean([q[1] for q in pads]) - i_["origin"][1]) / scale)
            box["p"] = po.plan(i_["mask"], i_["plan_fence_x"], i_["plan_fence_y"], budget, battery, base_near=near,
                               view=view, min_flights=len(pads), outer_fence=(i_["fence_x"], i_["fence_y"]),
                               homes=[((q[0] - i_["origin"][0]) / scale, (q[1] - i_["origin"][1]) / scale)
                                      for q in pads] if homes else None)
        except Exception as e:
            box["error"] = e

    worker = threading.Thread(target=work)
    worker.start()
    state = po.hold_while(scout, state[0].copy(), worker.is_alive, state)
    worker.join()
    view.show()
    view.close()
    po.PLAN_VIEW.clear()
    if "error" in box:
        raise box["error"]
    if "p" not in box:
        raise SystemExit("Planning failed; see the error above.")
    inp, p = box["inp"], box["p"]
    result = {"field": field, "survey": survey, "survey_altitude_m": round(h, 1),
              "battery": battery, "battery_reserve": 0.2,
              "check": po.check(field, scale, inp), "planning_seconds": round(time.perf_counter() - t0, 1),
              "hexagons": p["count"], "flights": len(p["flights"]),
              "tour_length_m": round(p["tour_length"] * scale, 1), "placement": p["graph"]["placement"],
              "origin_m": [float(c) for c in inp["origin"]]}
    print(json.dumps(result, indent=1))
    os.makedirs(out_dir, exist_ok=True)
    try:
        po.figures(img, inp, p, scale, out_dir, field, result)
    except Exception as e:
        print(f"could not draw the plan: {e}")
    result["missions"] = po.flights_for_drone(p, inp["origin"], scale)
    result["fence_clearance"] = po.fence_clearance(field, scale, result["missions"])
    result.update(po.hex_layers(p, inp["origin"], scale))
    with open(os.path.join(out_dir, f"plan_{field}.json"), "w") as f:
        json.dump(result, f)
    scout.overlay = "plan shared, to its pad"
    state = po.goto(scout, [pads[0][0], pads[0][1], h], state=state, phase="to base")
    result["source"] = "this run"
    result["survey_seconds"] = round(po.TRACE[-1][0], 1) if po.TRACE else None
    return result, np.array(state[0], float)


# --------------------------------------------------------------------------- flying

class Drone:
    def __init__(self, i, pad, alt):
        self.i, self.pad, self.alt = i, pad, alt
        self.queue, self.pilot, self.task, self.last_i = [], None, None, 0
        self.ready_at, self.alive, self.started = 0.0, True, None
        self.charge = None                                  # battery left, in the planner's energy units (None: unknown)
        self.flown = []                                     # (task id, start, end)
        self.swaps = 0


def survey_pilot(pad, centre, height, hover_s, speed):
    """Scout: climb at the pad, fly over the centre of the field, hover there while planning; stays in the air."""
    p = qm.Pilot([(pad[0], pad[1], False), (centre[0], centre[1], True), (pad[0], pad[1], False)],
                 height, speed, hover_s, pad=pad, dt=DT)
    p.targets = p.targets[:3]                    # back above its pad at survey height, no landing: it comes
    p.point_index = p.point_index[:3]            # straight down into its first flight
    return p


def return_pilot(pos, pad, alt, speed):
    """Fault: fly straight back to the pad at the drone's own height and land."""
    p = qm.Pilot([(pad[0], pad[1], False), (pad[0], pad[1], False)], alt, speed, 0.0, pad=pad, dt=DT)
    p.targets[0] = ((float(pos[0]), float(pos[1]), alt), True, 0.0)
    return p


def run(fleet, plan, tasks, method, k, pads, alts, times, speed, hover, fail=None, fail_at=0.4,
        survey=True, survey_height=16.0, start=None, live=None, live_map=None, scenario=None, photos=None):
    """Fly the whole mission. Returns the measures and the record of who flew what.
    `scenario` (case 17) can hook in: when the plan is shared, when a drone lands, at every step, and when a
    broken drone's work goes to auction."""
    base = tasks[0]["points"][0][:2]
    centre = tuple(np.mean([p[:2] for t in tasks for p in t["points"] if p[2]], axis=0))
    drones = [Drone(i, pads[i], alts[i]) for i in range(k)]
    full = plan["battery"] * (1 - plan.get("battery_reserve", 0.2)) if plan.get("battery") else None
    for dr in drones:                                       # every drone starts on a full battery
        dr.charge = full
    all_hexes = set().union(*[hexes(t) for t in tasks])
    visited, owner = set(), {}
    tasks = {t["id"]: t for t in tasks}
    dur = {t: [times(tasks[t], pads[d], alts[d]) for d in range(k)] for t in tasks}
    messages, events, auction_log = 0, [], []

    plan_s = min(float(plan.get("planning_seconds", 30.0)), 60.0)
    if survey:
        drones[0].pilot = survey_pilot(pads[0], centre, survey_height, plan_s, speed)
        drones[0].task = "survey"
        drones[0].started = 0.0
    shared = not survey                                     # plan shared with the fleet yet?

    def share_out(t):
        nonlocal messages
        ids = sorted(tasks)
        if method in ("zones", "zones+auction") and all(tasks[i].get("home") is not None for i in ids):
            q = [[i for i in ids if tasks[i]["home"] == d] for d in range(k)]   # pads spread out: own area
        elif method in ("zones", "zones+auction"):
            q = zones([tasks[i] for i in ids], k, base, {i: dur[i][0] + SWAP for i in ids})
        elif method == "lpt":
            q = lpt([tasks[i] for i in ids], k, dur)
        else:
            free = {d: t for d in range(k)}
            if survey:                                       # the scout first comes down to its own height
                free[0] = t + (survey_height - alts[0]) / speed
            won, messages, _ = auction(ids, list(range(k)), free, dur, auction_log)
            q = [[i for i in ids if won[i] == d] for d in range(k)]
            q = [sorted(qq, key=lambda i: [r["task"] for r in auction_log].index(i)) for qq in q]
        for d in range(k):
            drones[d].queue = list(q[d])
        events.append({"t": round(t, 1), "what": f"plan shared, flights shared out by {method}",
                       "queues": [list(map(int, qq)) for qq in q]})
        if scenario is not None:
            scenario.on_shared(ctx, t)

    def projected_free(d, t):
        dr = drones[d]
        f = max(t, dr.ready_at)
        if dr.pilot is not None and isinstance(dr.task, int):
            f = max(f, dr.started + dur[dr.task][d]) + SWAP
        return f + sum(dur[q][d] + SWAP for q in dr.queue)

    def fault(dr, t, pos):
        nonlocal messages
        dr.alive = False
        left = []
        if isinstance(dr.task, int):
            tk = tasks[dr.task]
            todo = hexes(tk) - visited
            if todo:
                new_id = max(tasks) + 1
                pts = [(x, y, h and tk["nodes"][j] in todo) for j, (x, y, h) in enumerate(tk["points"])]
                tasks[new_id] = {"id": new_id, "name": f"rest of {tk['name']}", "points": pts,
                                 "nodes": tk["nodes"], "of": tk["of"]}
                dur[new_id] = [times(tasks[new_id], pads[d], alts[d]) for d in range(k)]
                left.append(new_id)
            dr.flown.append((dr.task, dr.started, t))
        left += dr.queue
        dr.queue = []
        dr.task = "return"
        dr.pilot = return_pilot(pos, dr.pad, dr.alt, speed)
        lost = set().union(*[hexes(tasks[i]) for i in left]) - visited if left else set()
        ev = {"t": round(t, 1), "what": f"drone {dr.i + 1} fault, returns to its pad", "drone": dr.i,
              "xy": [round(float(pos[0]), 3), round(float(pos[1]), 3)],
              "unfinished_hexagons": len(lost), "unfinished_flights": [tasks[i]["name"] for i in left]}
        if method in ("auction", "zones+auction") and left:
            if scenario is not None and hasattr(scenario, "reauction"):
                won = scenario.reauction(ctx, left, dr, t)
            else:
                alive = [d.i for d in drones if d.alive]
                free = {d: projected_free(d, t) for d in alive}
                rlog = []
                won, m, _ = auction(left, alive, free, dur, rlog, round0=len(auction_log))
                messages += m + (len(drones) - 1)               # + the fault broadcast
                auction_log.extend(rlog)
                for r in rlog:
                    drones[r["winner"]].queue.append(r["task"])
            ev["reauction"] = {tasks[i]["name"]: f"drone {won[i] + 1}" for i in left if i in won}
        events.append(ev)

    def in_transit(dr):
        """Taking off, climbing or coming down above its own pad (the first or last target of a flight)."""
        p = dr.pilot
        return p is not None and (p.i == 0 or p.i >= len(p.targets) - 1)

    def column(dr, z):
        """Heights the drone passes through while it goes up or down above its pad."""
        p = dr.pilot
        tz = p.targets[min(p.i, len(p.targets) - 1)][0][2]
        return min(z, tz) - co.H_SAFE, max(z, tz) + co.H_SAFE

    def must_hold(dr, pos, nxt):
        """Online safety rules. A drone going up or down needs the column above its pad clear before it
        starts; once it has started, the others keep out of that column. Between cruising drones (each at
        its own height) the lower number goes first, as in case 13."""
        d = dr.i
        for e, other in enumerate(drones):
            if e == d or other.pilot is None or (pos[e][2] < 0.1 and nxt[2] < 0.1):
                continue                                    # a drone parked on its own pad is never in the way
            dh = math.hypot(*(nxt[:2] - pos[e][:2]))
            if dh >= co.D_SAFE + BRAKE:
                continue
            if in_transit(dr) and not dr.committed and not in_transit(other):
                lo, hi = column(dr, pos[d][2])
                if lo < pos[e][2] < hi:
                    return True                             # wait at the gate: someone is in the column
            if in_transit(other) and other.committed and not in_transit(dr):
                lo, hi = column(other, pos[e][2])
                if lo < nxt[2] < hi:
                    return True                             # keep out of a column in use
            if in_transit(dr) and dr.committed:
                continue                                    # it owns its column: keep going up or down
            if e < d and dh < co.D_SAFE and abs(nxt[2] - pos[e][2]) < co.H_SAFE:
                return True
        return False

    def add_messages(n):
        nonlocal messages
        messages += n

    def new_task(name, points, nodes):
        tid = max(tasks) + 1
        tasks[tid] = {"id": tid, "name": name, "points": points, "nodes": nodes, "of": tid}
        dur[tid] = [times(tasks[tid], pads[d], alts[d]) for d in range(k)]
        return tid

    import types
    ctx = types.SimpleNamespace(drones=drones, tasks=tasks, dur=dur, visited=visited, owner=owner, events=events,
                                pads=pads, alts=alts, k=k, speed=speed, hover=hover, fleet=fleet, plan=plan,
                                fault=lambda dr, t, p: fault(dr, t, p), projected_free=lambda d, t: projected_free(d, t),
                                add_messages=add_messages, new_task=new_task, auction_log=auction_log,
                                live_map=live_map, all_hexes=all_hexes, pos=None)
    for dr in drones:
        dr.committed, dr.phase = False, None
    pos = [np.array([*pads[d], 0.0]) for d in range(k)]
    if start is not None:                                    # the scout is still in the air from the survey
        pos[0] = np.array(start, float)
    fail_time = None
    if not survey:                                           # the plan is shared at once
        share_out(0.0)
        if fail is not None and fail < k:            # part-way through the broken drone's own work
            fail_time = fail_at * (projected_free(fail, 0.0) - SWAP)
    yaw, vel = [0.0] * k, [np.zeros(3) for _ in range(k)]
    t, holds, hits, min_sep, log, too_close = 0.0, 0, 0, float("inf"), [], 0
    while True:
        tick = time.time()
        for dr in drones:
            d = dr.i
            if dr.pilot is not None and dr.pilot.done:
                if dr.task == "survey":
                    shared = True
                    dr.charge = 0.0 if full is not None else None   # the scout's climb and hover aren't counted: swap
                    share_out(t)
                    if fail is not None and fail < k:        # part-way through the broken drone's own work
                        fail_time = t + fail_at * (projected_free(fail, t) - SWAP - t)
                elif isinstance(dr.task, int):
                    dr.flown.append((dr.task, dr.started, t))
                    if scenario is not None:
                        dr.ready_at = scenario.on_landed(ctx, dr, t)
                    elif full is None or tasks[dr.task].get("energy") is None:
                        dr.ready_at = t + SWAP                # no battery figures: swap after every flight
                    else:                                     # swap only when the next flight needs it
                        dr.charge -= tasks[dr.task]["energy"]
                        dr.ready_at = t
                dr.pilot, dr.task = None, None
            if dr.pilot is None and dr.alive and shared and dr.queue and t >= dr.ready_at and scenario is None \
                    and full is not None and dr.charge is not None and tasks[dr.queue[0]].get("energy") is not None \
                    and dr.charge < tasks[dr.queue[0]]["energy"]:
                dr.charge, dr.ready_at = full, t + SWAP       # not enough left for the next flight: swap first
                dr.swaps += 1
            if dr.pilot is None and dr.alive and shared and dr.queue and t >= dr.ready_at and \
                    (scenario is None or scenario.may_take_off(ctx, dr, t)):
                dr.task = dr.queue.pop(0)
                dr.pilot = qm.Pilot(tasks[dr.task]["points"], dr.alt, speed, hover, pad=dr.pad, dt=DT)
                dr.started, dr.last_i = t, 0
            if fail_time is not None and d == fail and dr.alive and t >= fail_time and dr.pilot is not None:
                fault(dr, t, pos[d])
            if dr.pilot is None:
                pos[d], yaw[d], vel[d], _ = fleet.step(d, [0, 0, 0], motors=False)
                continue
            v = dr.pilot.command(pos[d], t, vel[d])
            if dr.phase != (id(dr.pilot), dr.pilot.i):     # a new target: a new gate check
                dr.phase, dr.committed = (id(dr.pilot), dr.pilot.i), False
            if isinstance(dr.task, int):                    # hexagons whose photo hover is finished
                tk = tasks[dr.task]
                for j in range(dr.last_i, dr.pilot.i):
                    pi = dr.pilot.point_index[j] if j < len(dr.pilot.point_index) else None
                    if pi is not None and tk["points"][pi][2]:
                        n = tk["nodes"][pi]
                        if n not in visited:
                            visited.add(n)
                            owner[n] = d
                            if photos is not None:
                                photos.take(d, dr.task, n, tk["points"][pi][:2])
                            if live_map is not None:
                                live_map.photographed(n, d)
                dr.last_i = dr.pilot.i
            if must_hold(dr, pos, pos[d] + v * DT):
                v = np.zeros(3)
                holds += 1
            elif in_transit(dr) and np.linalg.norm(v) > 1e-3:
                dr.committed = True                         # the column is clear: go straight up or down
            if scenario is not None:                        # e.g. wind pushing the drone
                v = scenario.disturb(ctx, dr, v, pos[d])
            pos[d], yaw[d], vel[d], hit = fleet.step(d, qm.to_body(v, yaw[d]))
            hits += int(hit and pos[d][2] > 0.3)            # QLabs also flags touching the pad or the ground
        if scenario is not None:
            ctx.pos = pos
            scenario.step(ctx, t)
        for i in range(k):
            for j in range(i + 1, k):
                if pos[i][2] > 0.1 or pos[j][2] > 0.1:
                    min_sep = min(min_sep, float(np.linalg.norm(pos[i] - pos[j])))
                    if math.hypot(*(pos[i][:2] - pos[j][:2])) < co.D_SAFE and abs(pos[i][2] - pos[j][2]) < co.H_SAFE:
                        too_close += 1
        if live is not None or live_map is not None:
            status = [(scenario.status(ctx, dr, t) if scenario is not None and scenario.status(ctx, dr, t) else
                       "out of action" if not dr.alive and dr.pilot is None else
                       "survey" if dr.task == "survey" else
                       "returning (fault)" if dr.task == "return" else
                       "flying back to its pad" if isinstance(dr.task, int) and hexes(tasks[dr.task]) <= visited else
                       tasks[dr.task]["name"] if isinstance(dr.task, int) else
                       "battery swap" if t < dr.ready_at else "on its pad") for dr in drones]
            if live is not None:
                live.status = status
                live.show()
            if live_map is not None:
                live_map.update(pos, status, t)
        if int(round(t / DT)) % 10 == 0:
            log.append([round(t, 1)] + [round(float(c), 2) for p in pos for c in p])
        t += DT
        if fleet.realtime:
            time.sleep(max(0.0, DT / getattr(fleet, "time_scale", 1.0) - (time.time() - tick)))
        busy = any(dr.pilot is not None for dr in drones) or any(dr.queue and dr.alive for dr in drones) or \
            (scenario is not None and scenario.busy(ctx, t))
        if shared and not busy:
            break
        if t > 4 * 3600:
            break
    fleet.close()
    return {"method": method, "drones": k, "fault": None if fail is None else fail + 1,
            "time_s": round(t, 1), "hexagons": len(all_hexes), "visited": len(visited & all_hexes),
            "coverage": round(len(visited & all_hexes) / len(all_hexes), 3),
            "missed": sorted(int(n) for n in all_hexes - visited), "messages": messages,
            "battery_swaps": sum(d.swaps for d in drones) if full is not None else None,
            "hold_s": round(holds * DT, 1), "collisions": hits, "too_close_s": round(too_close * DT, 1),
            "min_separation_m": round(min_sep, 2) if math.isfinite(min_sep) else None,
            "events": events, "auction": auction_log,
            "flown": {d.i: [(tasks[a]["name"], round(s, 1), round(e, 1)) for a, s, e in d.flown] for d in drones},
            "owner": {int(n): int(d) for n, d in owner.items()},
            "points": {int(n): [round(x, 3), round(y, 3)] for tk in tasks.values()
                       for n, (x, y, h) in zip(tk["nodes"], tk["points"]) if h},
            "pads": [list(p) for p in pads], "alts": alts, "log": log,
            "rotation": plan.get("placement", {}).get("rotation", 0.0),
            "scenario": scenario.summary(ctx) if scenario is not None else None}


# --------------------------------------------------------------------------- main

def make_fleet(backend, field, scale, pads, camera, time_scale):
    if backend == "qlabs":
        return co.QLabsFleet(field, scale, pads, camera)
    if backend == "qlabs-shape":
        return co.QLabsShapeFleet(field, scale, pads, time_scale)
    return co.KinematicFleet(pads)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", choices=["kinematic", "qlabs", "qlabs-shape"], default="kinematic")
    ap.add_argument("--field", choices=["test_field", "real_field", "both"], default="both")
    ap.add_argument("--drones", type=int, default=0, help="fly this many drones (0: compare 2 and 3 drones)")
    ap.add_argument("--method", choices=["zones", "lpt", "auction", "zones+auction", "all"], default="all")
    ap.add_argument("--fault", type=int, default=2, help="drone number that has the fault (0: none)")
    ap.add_argument("--fault-at", type=float, default=0.4,
                    help="when, as a share of the broken drone's own planned work")
    ap.add_argument("--no-survey", action="store_true", help="skip the scout's climb and photo hover")
    ap.add_argument("--scale", type=float, default=0.25)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--hover", type=float, default=1.0)
    ap.add_argument("--camera", choices=["trailing", "overhead"], default="overhead")
    ap.add_argument("--time-scale", type=float, default=1.0)
    ap.add_argument("--live", choices=["downward", "front", "none"], default="downward",
                    help="qlabs: window with every drone's camera side by side")
    ap.add_argument("--plan-view", choices=["on", "off"], default="on",
                    help="qlabs: window that shows the scout's plan being made, step by step")
    ap.add_argument("--fence-clearance", type=float, default=0.3,
                    help="a hexagon centre closer than this to the fence (m) counts as no-go")
    ap.add_argument("--fence-height", type=float, default=0.6,
                    help="correct the overview photo for a fence this tall (m, 0.6 in the QLabs scene); 0 = off")
    ap.add_argument("--pads", choices=["ring", "spread"], default="ring",
                    help="ring: all pads round the middle; spread: pads half way out, each drone flies its own area")
    ap.add_argument("--buildings", type=int, default=3, help="buildings placed on free ground inside the field")
    ap.add_argument("--live-map", choices=["on", "off"], default=None,
                    help="window with the field from above, drawn while the drones fly (on by default in QLabs)")
    ap.add_argument("--saved-plan", action="store_true",
                    help="qlabs: use case 14's saved plan instead of a new photo and plan by the scout")
    a = ap.parse_args()
    fs.BUILDINGS, po.FENCE_CLEARANCE_M, po.FENCE_HEIGHT_M = a.buildings, a.fence_clearance, a.fence_height
    fields = ["test_field", "real_field"] if a.field == "both" else [a.field]
    methods = ["zones", "lpt", "auction", "zones+auction"] if a.method == "all" else [a.method]
    counts = [a.drones] if a.drones else [2, 3]
    times = Times(a.speed, a.hover)
    out = os.path.join(HERE, "out", a.backend)
    os.makedirs(out, exist_ok=True)
    results = []
    live_plan = a.backend == "qlabs" and not a.saved_plan
    for field in fields:
        plan = None if live_plan else load_plan(field)
        for k in counts:
            for fault in ([None, a.fault - 1] if a.fault else [None]):
                if fault is not None and fault >= k:
                    continue
                for m in methods:
                    alts = [co.ALT0 + co.DALT * d for d in range(k)]
                    live, start = None, None
                    if live_plan:                    # the scout photographs and plans in this run
                        layout = spread_pads(field, a.scale, k) if a.pads == "spread" else co.pads_for((0.0, 0.0), k)
                        pads = fs.clear_pads(field, a.scale, layout)   # off trees and houses
                        fleet = make_fleet(a.backend, field, a.scale, pads, a.camera, a.time_scale)
                        fs.place_calibration(fleet.qlabs, field, a.scale)
                        live = LiveView(fleet, a.live) if a.live != "none" else None
                        po.TRACE.clear()
                        plan, start = onsite_plan(fleet, field, a.scale, pads, out, live,
                                                  show_plan=a.plan_view != "off", homes=a.pads == "spread")
                        survey, height = False, plan["survey_altitude_m"]
                    else:
                        base = plan["missions"][0]["points"][0][:2]
                        pads = co.pads_for(base, k)
                        if a.backend.startswith("qlabs"):
                            pads = fs.clear_pads(field, a.scale, pads)
                        fleet = make_fleet(a.backend, field, a.scale, pads, a.camera, a.time_scale)
                        if a.backend == "qlabs" and a.live != "none":
                            live = LiveView(fleet, a.live)
                        survey, height = not a.no_survey, plan.get("survey_altitude_m") or 16.0
                    tasks = make_tasks(plan)
                    lmap = None
                    if (a.live_map or ("on" if a.backend != "kinematic" else "off")) == "on":
                        import live_map as lm
                        hexes = {n: c for t_ in tasks for n, p, c in zip(t_["nodes"], t_["points"], t_["centres"])
                                 if p[2]}                   # drawn on the hexagon's centre, also for an edge stop
                        lmap = lm.LiveMap(field, a.scale, hexes, plan.get("placement", {}).get("rotation", 0.0),
                                          pads=pads, title=f"Live map: {m}, {k} drones",
                                          nogo=plan.get("nogo_m", []), skipped=plan.get("skipped_m", []))
                    shots = PhotoSaver(fleet, os.path.join(out, "photos", time.strftime("%Y%m%d_%H%M%S")
                                                           + f"_{field}_{k}drones_{m}"))
                    r = run(fleet, plan, tasks, m, k, pads, alts, times, a.speed, a.hover, fail=fault,
                            fail_at=a.fault_at, survey=survey, survey_height=height, start=start, live=live,
                            live_map=lmap, photos=shots)
                    r["photos"] = shots.finish(field, a.scale)
                    if live is not None:
                        live.close()
                    if lmap is not None:
                        lmap.save(os.path.join(out, "charts", f"{field}_{k}_{m}_{'ok' if fault is None else 'fault'}_live_map.png"))
                        lmap.close()
                    if live_plan:                    # add the scout's survey to the time and the log
                        sv = plan.get("survey_seconds") or 0.0
                        r["time_s"] = round(r["time_s"] + sv, 1)
                        r["survey_seconds"] = sv
                        r["survey_log"] = [row[:4] for row in po.TRACE[::10]]
                    r.update({"field": field, "plan_source": plan["source"]})
                    results.append(r)
                    tag = "no fault" if fault is None else f"drone {fault + 1} fault"
                    print(f"{field} {k} drones {m:7s} {tag:13s}: {r['time_s'] / 60:5.1f} min, "
                          f"hexagons {r['visited']}/{r['hexagons']}, messages {r['messages']}, "
                          f"too close {r['too_close_s']} s, collisions {r['collisions']}")
                    name = f"{field}_{k}_{m}_{'ok' if fault is None else 'fault'}.json"
                    with open(os.path.join(out, name), "w") as f:
                        json.dump(r, f)
                    try:
                        import plot_auction
                        saved = plot_auction.trajectory(r, out, name[:-5])
                        folder = os.path.join(out, "charts")
                        print(f"  trajectory charts saved in {folder}: {', '.join(saved)}")
                        if a.backend != "kinematic" and sys.platform == "win32":
                            os.startfile(os.path.join(folder, saved[0]))     # open the top view
                    except Exception as e:           # a chart must never stop the run
                        print(f"  could not draw the trajectory: {e}")
    with open(os.path.join(out, "summary.json"), "w") as f:
        json.dump([{k_: v for k_, v in r.items() if k_ not in ("log", "owner", "points", "missed", "auction")}
                   for r in results], f, indent=1)


if __name__ == "__main__":
    main()
