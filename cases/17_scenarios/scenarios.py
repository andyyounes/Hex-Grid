"""
Case 17: scenarios. Things that happen to a drone fleet in a real field, and how the drones work it out together.

Every scenario flies the case 14 plan with several drones (zones + auction, case 15) and adds one event. Each one
is run twice with the stand-in drones: once without the drones reacting (the baseline) and once with their
coordination, so the effect can be measured. In QLabs only the coordinated version is flown.

  tractor    Part-way through, a tractor drives across the field. A drone that has it in its downward camera
             tells the others where it is and where it is heading. Every drone takes the hexagons in the
             tractor's path out of its route (they are not photographed with a tractor in them, and nobody flies
             low over people), goes around them, and when the tractor has left, the skipped hexagons are put up
             for auction as one extra flight.
  radio      Drone 2 breaks part-way, but radios only reach a few metres. Its unfinished work spreads from drone
             to drone (gossip) and is shared out by auction among the drones that know about it; a drone that
             hears about it later can still win flights nobody has started.
  charger    Five drones, one charger. Each drone charges only what its next flight needs; when several wait,
             the shortest charge goes first, and every request and booking is broadcast so all drones know the
             charger's queue.
  wind       The wind rises part-way through. Every drone measures it from the push its controller needs to hold
             each photo hover and shares the value; the flights nobody has started are re-cut for the battery
             with the wind's extra energy and auctioned again, so no flight eats into the 20% reserve.
  battery    Drone 2 has an old battery (half capacity). It checks at every step whether it still has enough to
             get home (point of no return), not just whether it has 20% left. When it must stop, it returns to
             its pad if it can, or lands on the nearest free hexagon if not, and the others take over its work.
  hotspots   The farmer marks three patches (for example yellowing crops) to photograph first. The drones
             auction a short hotspot flight before anything else; the scout, already in the air after the
             survey, usually wins it. Measured: how long until every hotspot is photographed.
  dusk       Low, orange light. The overview photo is darker and tinted, and the colour of every square is used
             to undo the tint (one straight-line fit per colour channel). Two drones each take an overview photo
             from a different spot and their no-go maps are merged, so one bad photo can't hide a tree.

Run from the repository root:
  python cases/17_scenarios/scenarios.py                                   # every scenario, stand-in drones
  python cases/17_scenarios/scenarios.py --scenario tractor
  python cases/17_scenarios/scenarios.py --scenario tractor --backend qlabs --field test_field
"""
import argparse
import heapq
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
for sub in ("", "cases/12_qdrone_sim", "cases/13_multi_drone", "cases/14_onsite_planning", "cases/15_fleet_auction"):
    sys.path.insert(0, os.path.join(ROOT, sub))
import auction as au  # noqa: E402
import coordinate as co  # noqa: E402
import qdrone_missions as qm  # noqa: E402

DT = au.DT
BATTERY = 250.0
RESERVE = 0.2
SCALE = 0.25
CAM_HALF_FOV = math.radians(35)            # the QDrone 2 downward camera, as in case 14's survey


# --------------------------------------------------------------------------- the hexagon graph of the plan

class Graph:
    """Hexagon centres of the plan (photo stops and pass-through hexagons) and which ones touch."""

    def __init__(self, tasks):
        self.xy = {}
        for t in tasks.values():
            for n, (x, y, _) in zip(t["nodes"], t["points"]):
                if n is not None:
                    self.xy[int(n)] = (float(x), float(y))
        ids = list(self.xy)
        P = np.array([self.xy[n] for n in ids])
        D = np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1])
        np.fill_diagonal(D, np.inf)
        self.spacing = float(np.min(D))
        self.nb = {n: [ids[j] for j in np.nonzero(D[i] < 1.2 * self.spacing)[0]] for i, n in enumerate(ids)}
        self.ids, self.P = ids, P

    def nearest(self, xy, allowed=None):
        best, bn = None, None
        for n, p in self.xy.items():
            if allowed is not None and n not in allowed:
                continue
            d = math.dist(p, xy)
            if best is None or d < best:
                best, bn = d, n
        return bn

    def path(self, a, b, blocked=frozenset(), cost=None):
        """A* from hexagon a to hexagon b around the blocked ones. cost(p, q) gives an edge's cost (default
        its length). Returns the list of hexagons, or None."""
        if a == b:
            return [a]
        cost = cost or (lambda p, q: math.dist(p, q))
        h = lambda n: math.dist(self.xy[n], self.xy[b]) * (0.5 if cost is not None else 1.0)
        best, prev, heap = {a: 0.0}, {}, [(h(a), 0.0, a)]
        while heap:
            _, g, n = heapq.heappop(heap)
            if n == b:
                out = [b]
                while out[-1] in prev:
                    out.append(prev[out[-1]])
                return out[::-1]
            if g > best.get(n, np.inf):
                continue
            for m in self.nb[n]:
                if m in blocked and m != b:
                    continue
                g2 = g + cost(self.xy[n], self.xy[m])
                if g2 < best.get(m, np.inf):
                    best[m], prev[m] = g2, n
                    heapq.heappush(heap, (g2 + h(m), g2, m))
        return None


def route_points(graph, stops, photo, blocked=frozenset(), start=None, end=None):
    """Points (x, y, photo?) and nodes for a route through `stops` in order, going around `blocked` hexagons
    on the hexagon graph. A stop is photographed the first time it is reached if it is in `photo`."""
    seq = ([start] if start is not None else []) + list(stops) + ([end] if end is not None else [])
    pts, nodes, seen = [], [], set()
    for i, n in enumerate(seq):
        leg = [n] if i == 0 else graph.path(seq[i - 1], n, blocked)
        if leg is None:                                   # cut off: fly straight (it stays at its height)
            leg = [seq[i - 1], n]
        for m in (leg if i == 0 else leg[1:]):
            take = m in photo and m not in seen and m in stops
            if take:
                seen.add(m)
            pts.append((*graph.xy[m], take))
            nodes.append(m)
    return pts, nodes


def energy_of(points, scale=SCALE, wind=(0.0, 0.0), v=1.0):
    """E = L + 2 * turning (case 4), in field units, with the wind's extra cost: a leg flown at ground speed v
    against an air flow w needs airspeed |v u - w|, and power grows with its square, so each leg costs
    L * (|v u - w| / v)^2. Without wind this is plain L."""
    e, w = 0.0, np.array(wind, float)
    for i in range(1, len(points)):
        a, b = np.array(points[i - 1][:2]), np.array(points[i][:2])
        L = float(np.linalg.norm(b - a))
        if L < 1e-9:
            continue
        u = (b - a) / L
        air = float(np.linalg.norm(v * u - w)) / v
        e += L / scale * air ** 2
        if 0 < i < len(points) - 1:
            c = np.array(points[i + 1][:2]) - b
            if np.linalg.norm(c) > 1e-9:
                cosang = np.clip(u @ (c / np.linalg.norm(c)), -1, 1)
                e += 2 * math.acos(cosang)
    return e


def midair(ctx, dr, t, pos, rest_pts, rest_nodes, name):
    """Give a flying drone a new route from where it is now: the rest of its work, then back to its pad."""
    pad = (float(dr.pad[0]), float(dr.pad[1]), False)
    base = ctx.tasks[0]["points"][0]
    pts = [pad] + list(rest_pts) + [(base[0], base[1], False), pad]
    nodes = [None] + list(rest_nodes) + [None, None]
    tid = ctx.new_task(name, pts, nodes)
    p = qm.Pilot(pts, dr.alt, ctx.speed, ctx.hover, pad=dr.pad, dt=DT)
    p.targets[0] = ((float(pos[0]), float(pos[1]), dr.alt), True, 0.0)   # no climb: it is already up there
    dr.task, dr.pilot, dr.started, dr.last_i, dr.phase = tid, p, t, 0, None
    return tid


def remaining(ctx, dr):
    """The part of a flying drone's route it has not reached yet: points and nodes (without the way home)."""
    tk = ctx.tasks[dr.task]
    pi = None
    for j in range(dr.pilot.i, len(dr.pilot.point_index)):
        if dr.pilot.point_index[j] is not None:
            pi = dr.pilot.point_index[j]
            break
    if pi is None:
        return [], []
    end = len(tk["points"]) - 1
    return tk["points"][pi:end], tk["nodes"][pi:end]


def give_by_auction(ctx, tids, t, among=None):
    """Share new flights out by auction (case 15): lowest projected finish time wins. Returns {task: drone}."""
    alive = [d.i for d in ctx.drones if d.alive] if among is None else among
    if not alive or not tids:
        return {}
    free = {d: ctx.projected_free(d, t) for d in alive}
    rlog = []
    won, m, _ = au.auction(list(tids), alive, free, ctx.dur, rlog, round0=len(ctx.auction_log))
    ctx.add_messages(m)
    ctx.auction_log.extend(rlog)
    for r in rlog:
        ctx.drones[r["winner"]].queue.append(r["task"])
    return won


# --------------------------------------------------------------------------- scenarios

class Scenario:
    name = "none"

    def __init__(self, smart=True, **kw):
        self.smart, self.kw, self.log = smart, kw, []

    def setup(self, plan, tasks, k, field, scale):
        self.field, self.scale = field, scale

    def on_shared(self, ctx, t):
        self.graph = Graph(ctx.tasks)

    def on_landed(self, ctx, dr, t):
        return t + au.SWAP

    def may_take_off(self, ctx, dr, t):
        return True

    def step(self, ctx, t):
        pass

    def disturb(self, ctx, dr, v, p):
        return v

    def status(self, ctx, dr, t):
        return None

    def busy(self, ctx, t):
        return False

    def summary(self, ctx):
        return {"scenario": self.name, "smart": self.smart, "log": self.log}

    def fail(self, k):
        return None                                        # drone index that breaks (case 15's fault)


class Tractor(Scenario):
    name = "tractor"

    def __init__(self, smart=True, appear=0.25, speed=0.2, radius=0.7, margin=0.45, horizon=30.0, **kw):
        super().__init__(smart, **kw)
        self.appear, self.v, self.radius, self.margin, self.horizon = appear, speed, radius, margin, horizon
        self.pos = self.vel = None
        self.started = self.gone = False
        self.seen_at, self.est, self.blocked = None, None, set()
        self.deferred, self.track, self.sightings = set(), [], 0
        self.over_tractor_s, self.spoiled = 0.0, set()
        self.shape, self.revisit, self.version, self.filtered = None, None, 0, {}
        self.t_in = self.t_out = None

    def _start(self, ctx, t, target):
        xs = [p[0] for p in self.graph.xy.values()]
        self.pos = np.array([min(xs) - 1.0, float(target[1])])   # it drives in from the west, east along a row
        self.vel = np.array([self.v, 0.0])
        self.x_end = max(xs) + 1.0
        self.started, self.t_in = True, t
        self.log.append({"t": round(t, 1), "what": "tractor enters the field"})
        q = getattr(ctx.fleet, "qlabs", None)
        if q is not None:
            from qvl.basic_shape import QLabsBasicShape
            self.shape = QLabsBasicShape(q)
            self.shape.spawn_id(7777, [float(self.pos[0]), float(self.pos[1]), 0.2], [0, 0, 0], [0.7, 0.4, 0.4],
                                QLabsBasicShape.SHAPE_CUBE, waitForConfirmation=False)
            self.shape.set_material_properties(color=[0.85, 0.55, 0.05], roughness=0.6, metallic=False,
                                               waitForConfirmation=False)

    def _when(self, ctx):
        """The tractor turns up so that it crosses a drone's path about when the drone gets there: the drone's
        time to each stop ahead (legs at its speed, 2 s per photo stop) against the tractor's (x - x_west) / v."""
        x0 = min(p[0] for p in self.graph.xy.values()) - 1.0
        for dr in ctx.drones:
            if dr.pilot is None or not isinstance(dr.task, int):
                continue
            pts, nodes = remaining(ctx, dr)
            here, eta = np.array(ctx.pos[dr.i][:2]), 0.0
            for (x, y, h), n in zip(pts, nodes):            # legs at 1 m/s, 2 s per photo stop (hover, braking)
                eta += float(np.linalg.norm(np.array([x, y]) - here)) / ctx.speed
                here = np.array([x, y])
                if h and n is not None:
                    eta += ctx.hover + 1.0
                    if eta > 8.0 and abs(eta - (x - x0) / self.v) < 1.5:
                        return (x, y)
        return None

    def _swath(self):
        """Hexagons in the tractor's way: where it was last seen and where it will be in the next `horizon` s."""
        p0, v = self.est
        r = self.radius + self.margin + self.graph.spacing / 2
        out = set()
        for n, q in self.graph.xy.items():
            q = np.array(q)
            seg = v * self.horizon
            s = np.clip(((q - p0) @ seg) / max(seg @ seg, 1e-9), 0, 1)
            if np.linalg.norm(q - (p0 + s * seg)) < r:
                out.add(n)
        return out

    def _reroute(self, ctx, t):
        """Every flying drone whose remaining route touches the blocked hexagons gets a new one around them."""
        for dr in ctx.drones:
            if dr.pilot is None or not isinstance(dr.task, int) or not dr.alive:
                continue
            pts, nodes = remaining(ctx, dr)
            if not any(n in self.blocked for n in nodes if n is not None):
                continue
            stops = [n for (x, y, h), n in zip(pts, nodes) if h and n is not None and n not in ctx.visited]
            keep = [n for n in stops if n not in self.blocked]
            self.deferred |= {n for n in stops if n in self.blocked}
            here = self.graph.nearest(ctx.pos[dr.i][:2], allowed=set(self.graph.xy) - self.blocked)
            base = self.graph.nearest(ctx.tasks[0]["points"][0][:2])
            rp, rn = route_points(self.graph, keep, set(keep), self.blocked, start=here, end=base)
            midair(ctx, dr, t, ctx.pos[dr.i], rp, rn, f"{ctx.tasks[dr.task]['name']} (around the tractor)")
            ctx.add_messages(0)

    def may_take_off(self, ctx, dr, t):
        if not self.smart or not self.blocked or not dr.queue:
            return True
        tid = dr.queue[0]
        if self.filtered.get(tid) == self.version:
            return True
        tk = ctx.tasks[tid]
        if not any(n in self.blocked for n in tk["nodes"] if n is not None):
            return True
        stops = [n for (x, y, h), n in zip(tk["points"], tk["nodes"]) if h and n not in ctx.visited]
        keep = [n for n in stops if n not in self.blocked]
        self.deferred |= {n for n in stops if n in self.blocked}
        base = self.graph.nearest(tk["points"][0][:2])
        rp, rn = route_points(self.graph, keep, set(keep), self.blocked, start=base, end=base)
        new = ctx.new_task(f"{tk['name']} (around the tractor)", rp, rn)
        self.filtered[new] = self.version
        dr.queue[0] = new
        return True

    def step(self, ctx, t):
        if not self.started:
            if len(ctx.visited) >= self.appear * len(ctx.all_hexes) and int(round(t / DT)) % 10 == 0:
                target = self._when(ctx)
                if target is not None:
                    self._start(ctx, t, target)
            return
        if not self.gone:
            self.pos = self.pos + self.vel * DT
            self.track.append((round(t, 1), round(float(self.pos[0]), 3), round(float(self.pos[1]), 3)))
            if self.shape is not None and int(round(t / DT)) % 10 == 0:
                self.shape.set_transform([float(self.pos[0]), float(self.pos[1]), 0.2], [0, 0, 0], [0.7, 0.4, 0.4],
                                         waitForConfirmation=False)
            if self.pos[0] > self.x_end:
                self.gone, self.t_out = True, t
                self.log.append({"t": round(t, 1), "what": "tractor leaves the field"})
                if self.shape is not None:
                    self.shape.set_transform([0, 0, -5], [0, 0, 0], [0.1, 0.1, 0.1], waitForConfirmation=False)
        # what the drones see: a drone in the air has the tractor in its camera if it is inside its footprint
        for dr in ctx.drones:
            p = ctx.pos[dr.i]
            if p[2] > 0.3 and not self.gone:
                d = math.hypot(p[0] - self.pos[0], p[1] - self.pos[1])
                if d < self.radius + 0.3:
                    self.over_tractor_s += DT
                if dr.pilot is not None and dr.pilot.hovering and d < p[2] * math.tan(CAM_HALF_FOV) * 0.6:
                    self.spoiled.add((dr.i, id(dr.pilot), dr.pilot.i))   # a photo with the tractor in it
                if self.smart and d < p[2] * math.tan(CAM_HALF_FOV) and int(round(t / DT)) % 10 == 0:
                    first = self.seen_at is None
                    if self.est is not None and self.seen_at is not None and t - self.seen_at > 0.4:
                        vel = (self.pos - self.est[0]) / (t - self.seen_at)
                    else:
                        vel = self.vel if self.est is None else self.est[1]
                    self.est, self.seen_at = (self.pos.copy(), vel), t
                    self.sightings += 1
                    if first or self.sightings % 10 == 0:           # broadcast: first sighting and every 5 s
                        ctx.add_messages(ctx.k - 1)
                        new = self._swath() - self.blocked
                        if new or first:
                            self.blocked |= new
                            self.version += 1
                            if first:
                                self.log.append({"t": round(t, 1), "what": f"drone {dr.i + 1} sees the tractor",
                                                 "blocked": len(self.blocked)})
                            self._reroute(ctx, t)
        if self.smart and self.blocked and self.est is not None:
            p0, v = self.est
            since = t - self.seen_at
            ahead = p0 + v * since
            if self.gone and ahead[0] > self.x_end:                # it has left: free the hexagons again
                self.blocked = set()
                self.version += 1
                todo = sorted(n for n in self.deferred if n not in ctx.visited)
                self.log.append({"t": round(t, 1), "what": "tractor gone: skipped hexagons put up for auction",
                                 "hexagons": len(todo)})
                ctx.add_messages(ctx.k - 1)
                if todo:
                    base = self.graph.nearest(ctx.tasks[0]["points"][0][:2])
                    order, cur, left = [], base, set(todo)
                    while left:
                        nxt = min(left, key=lambda n: math.dist(self.graph.xy[cur], self.graph.xy[n]))
                        order.append(nxt)
                        left.remove(nxt)
                        cur = nxt
                    rp, rn = route_points(self.graph, order, set(order), start=base, end=base)
                    tid = ctx.new_task("tractor revisit", rp, rn)
                    won = give_by_auction(ctx, [tid], t)
                    self.revisit = {"task": tid, "hexagons": len(todo), "drone": won.get(tid, -1) + 1}
        if ctx.live_map is not None:
            ctx.live_map.markers = [] if self.gone or not self.started else \
                [(float(self.pos[0]), float(self.pos[1]), self.radius, (0, 140, 255), "tractor")]

    def busy(self, ctx, t):
        return self.started and not self.gone or (self.smart and bool(self.blocked))

    def summary(self, ctx):
        s = super().summary(ctx)
        s.update({"enter_s": self.t_in, "leave_s": self.t_out, "sightings": self.sightings,
                  "skipped_then_revisited": len(self.deferred), "revisit": self.revisit,
                  "seconds_low_over_tractor": round(self.over_tractor_s, 1),
                  "photos_with_tractor": len(self.spoiled), "track": self.track[::20]})
        return s


class Radio(Scenario):
    name = "radio"

    def __init__(self, smart=True, radio_range=3.0, fail_drone=1, **kw):
        super().__init__(smart, **kw)
        self.R, self.fail_drone = radio_range, fail_drone
        self.pending, self.knows, self.t_fault, self.assigned = [], set(), None, {}
        self.t_all_know, self.t_assigned, self.stable_since, self.gossip = None, None, None, 0
        self.unreachable = set()

    def fail(self, k):
        return self.fail_drone if self.fail_drone < k else None

    def reauction(self, ctx, left, broken, t):
        if not self.smart:                                  # full range: case 15's instant auction
            won = give_by_auction(ctx, left, t)
            ctx.add_messages(ctx.k - 1)
            self.t_fault = self.t_assigned = self.t_all_know = t
            return won
        self.pending, self.knows, self.t_fault = list(left), {broken.i}, t
        self.log.append({"t": round(t, 1), "what": f"drone {broken.i + 1} breaks; its radio reaches {self.R} m"})
        return {}

    def step(self, ctx, t):
        if not self.smart or self.t_fault is None or int(round(t / DT)) % 10:
            return
        alive = {d.i for d in ctx.drones if d.alive}
        nodes = alive | {d.i for d in ctx.drones if d.pilot is not None or d.i in self.knows}
        before = set(self.knows)
        for i in list(before):                              # one hop every 0.5 s
            for j in nodes - self.knows:
                if np.linalg.norm(ctx.pos[i] - ctx.pos[j]) <= self.R:
                    self.knows.add(j)
                    self.gossip += 1
                    ctx.add_messages(1)
        knowing_alive = sorted(self.knows & alive)
        if self.knows != before:
            self.stable_since = t
        if alive <= self.knows and self.t_all_know is None:
            self.t_all_know = t
            self.log.append({"t": round(t, 1), "what": "every working drone knows about the open work"})
        if self.stable_since is None:
            self.stable_since = t
        settle = alive <= self.knows or t - self.stable_since >= 2.0
        open_ids = [tid for tid in self.pending if not any(tid == d.task for d in ctx.drones)]
        newcomers = set(knowing_alive) - set(self.assigned.get("among", []))
        if knowing_alive and settle and open_ids and (not self.assigned or newcomers):
            for d in ctx.drones:                           # take back flights nobody has started
                d.queue = [q for q in d.queue if q not in open_ids]
            won = give_by_auction(ctx, open_ids, t, among=knowing_alive)
            self.assigned = {"among": knowing_alive, "won": {int(k_): int(v) for k_, v in won.items()}}
            self.log.append({"t": round(t, 1), "what": "auction among the drones that know",
                             "drones": [d + 1 for d in knowing_alive]})
            if self.t_assigned is None:
                self.t_assigned = t

    def busy(self, ctx, t):
        return self.smart and self.t_fault is not None and self.t_assigned is None

    def status(self, ctx, dr, t):
        if self.smart and self.t_fault is not None and self.t_all_know is None and dr.alive:
            return None if dr.i in self.knows else None
        return None

    def summary(self, ctx):
        s = super().summary(ctx)
        s.update({"range_m": self.R if self.smart else None, "fault_s": self.t_fault,
                  "all_know_after_s": None if self.t_all_know is None else round(self.t_all_know - self.t_fault, 1),
                  "assigned_after_s": None if self.t_assigned is None else round(self.t_assigned - self.t_fault, 1),
                  "gossip_messages": self.gossip})
        return s


class Charger(Scenario):
    name = "charger"

    def __init__(self, smart=True, chargers=1, ratio=1.0, **kw):
        super().__init__(smart, **kw)
        self.P, self.ratio = chargers, ratio
        self.battery, self.waiting, self.free_at, self.busy_log = {}, [], [], []
        self.charging = {}

    def on_shared(self, ctx, t):
        super().on_shared(ctx, t)
        self.energy = {tid: (float(self.plan["missions"][tid]["planned_energy"]) if tid < len(self.plan["missions"])
                             else energy_of(tk["points"], self.scale)) for tid, tk in ctx.tasks.items()}
        sec_per_unit = sum(ctx.dur[i][0] for i in range(len(self.plan["missions"]))) / \
            sum(float(m["planned_energy"]) for m in self.plan["missions"])
        self.endurance = BATTERY * sec_per_unit
        self.rate = BATTERY / (self.ratio * self.endurance)
        self.battery = {d.i: BATTERY for d in ctx.drones}
        self.free_at = [0.0] * self.P
        self.log.append({"t": round(t, 1), "what": f"{self.P} charger(s); a full charge takes "
                                                   f"{BATTERY / self.rate / 60:.1f} min"})

    def setup(self, plan, tasks, k, field, scale):
        super().setup(plan, tasks, k, field, scale)
        self.plan = plan

    def E(self, ctx, tid):
        if tid not in self.energy:
            self.energy[tid] = energy_of(ctx.tasks[tid]["points"], self.scale)
        return self.energy[tid]

    def on_landed(self, ctx, dr, t):
        self.battery[dr.i] -= self.E(ctx, dr.task)
        return t + 5.0                                     # off the drone's pad and into the queue if needed

    def may_take_off(self, ctx, dr, t):
        if not dr.queue:
            return False
        need = self.E(ctx, dr.queue[0]) + RESERVE * BATTERY
        if self.battery[dr.i] >= need - 1e-6:
            return True
        if dr.i not in self.charging and all(w[2] != dr.i for w in self.waiting):
            target = BATTERY if not self.smart else min(BATTERY, need)
            self.waiting.append((t, target - self.battery[dr.i], dr.i, target))
            ctx.add_messages(ctx.k - 1)                    # charge request, heard by every drone
        return False

    def step(self, ctx, t):
        for d, (end, target) in list(self.charging.items()):
            if t >= end:
                self.battery[d] = target
                del self.charging[d]
        if not self.waiting:
            return
        key = (lambda w: (w[1], w[0])) if self.smart else (lambda w: w[0])
        self.waiting.sort(key=key)
        for p in range(self.P):
            if self.free_at[p] <= t and self.waiting:
                arr, amount, d, target = self.waiting.pop(0)
                end = t + amount / self.rate
                self.free_at[p] = end
                self.charging[d] = (end, target)
                self.busy_log.append((d, p, round(arr, 1), round(t, 1), round(end, 1)))
                ctx.add_messages(ctx.k - 1)                # booking broadcast

    def status(self, ctx, dr, t):
        if dr.i in self.charging:
            return f"charging ({self.battery[dr.i]:.0f} -> {self.charging[dr.i][1]:.0f})"
        if any(w[2] == dr.i for w in self.waiting):
            return "waiting for the charger"
        return None

    def busy(self, ctx, t):
        return bool(self.waiting or self.charging)

    def summary(self, ctx):
        s = super().summary(ctx)
        wait = sum(start - arr for _, _, arr, start, _ in self.busy_log)
        s.update({"chargers": self.P, "ratio": self.ratio, "charges": self.busy_log,
                  "waiting_s": round(wait, 1), "full_charge_min": round(BATTERY / self.rate / 60, 2),
                  "policy": "partial, shortest first" if self.smart else "full, first come first served"})
        return s


class Wind(Scenario):
    name = "wind"

    def __init__(self, smart=True, w_start=(0.0, 0.0), w_end=(0.45, 0.1), rise_at=0.25, **kw):
        super().__init__(smart, **kw)
        self.w0, self.w1, self.rise_at = np.array(w_start, float), np.array(w_end, float), rise_at
        self.w, self.t_rise, self.est, self.samples = self.w0.copy(), None, {}, {}
        self.recut, self.flights_into_reserve = None, None

    def disturb(self, ctx, dr, v, p):
        if p[2] > 0.1:
            if dr.pilot is not None and dr.pilot.hovering:   # the push the controller needs = - wind
                self.samples.setdefault(dr.i, []).append(np.array(v[:2]))
            return v + np.array([self.w[0], self.w[1], 0.0])
        return v

    def step(self, ctx, t):
        if self.t_rise is None and len(ctx.visited) >= self.rise_at * len(ctx.all_hexes):
            self.t_rise = t
            self.log.append({"t": round(t, 1), "what": f"wind rises to {np.linalg.norm(self.w1):.2f} m/s"})
        if self.t_rise is not None:
            a = min(1.0, (t - self.t_rise) / 20.0)
            self.w = (1 - a) * self.w0 + a * self.w1
        if int(round(t / DT)) % 20:
            return
        for d, s in list(self.samples.items()):
            if len(s) >= 20:                                 # 1 s of hover
                e = -np.mean(s[-20:], axis=0)
                old = self.est.get(d)
                self.est[d] = e
                self.samples[d] = []
                if old is None or np.linalg.norm(e - old) > 0.05:
                    ctx.add_messages(ctx.k - 1)              # share the new wind value
        if self.smart and self.est:
            w_hat = np.mean(list(self.est.values()), axis=0)
            hist = getattr(self, "w_hist", [])[-2:] + [w_hat]
            self.w_hist = hist
            steady = len(hist) == 3 and max(np.linalg.norm(h_ - w_hat) for h_ in hist) < 0.02
            done = np.array(self.recut["wind_estimate"]) if self.recut and "wind_estimate" in self.recut else None
            if steady and np.linalg.norm(w_hat) > 0.2 and (done is None or np.linalg.norm(w_hat - done) > 0.05):
                self._recut(ctx, t, w_hat)

    def _recut(self, ctx, t, w_hat):
        """Flights nobody has started: cut the rest of the tour again with the wind's energy, then auction."""
        open_ids = [q for d in ctx.drones for q in d.queue]
        if not open_ids:
            self.recut = {"t": round(t, 1), "flights_before": 0, "flights_after": 0}
            return
        stops = [n for tid in sorted(open_ids) for (x, y, h), n in zip(ctx.tasks[tid]["points"], ctx.tasks[tid]["nodes"])
                 if h and n not in ctx.visited]
        base = self.graph.nearest(ctx.tasks[0]["points"][0][:2])
        usable = BATTERY * (1 - RESERVE)
        flights, cur = [], []
        for n in stops:                                       # greedy cut along the tour, in tour order
            trial = cur + [n]
            rp, _ = route_points(self.graph, trial, set(trial), start=base, end=base)
            if cur and energy_of(rp, self.scale, w_hat) > usable:
                flights.append(cur)
                cur = [n]
            else:
                cur = trial
        if cur:
            flights.append(cur)
        for d in ctx.drones:
            d.queue = []
        new = []
        for i, f in enumerate(flights):
            rp, rn = route_points(self.graph, f, set(f), start=base, end=base)
            new.append(ctx.new_task(f"wind flight {i + 1}", rp, rn))
        give_by_auction(ctx, new, t)
        self.recut = {"t": round(t, 1), "wind_estimate": [round(float(c), 3) for c in w_hat],
                      "flights_before": len(open_ids), "flights_after": len(new)}
        self.log.append({"t": round(t, 1), "what": "unstarted flights re-cut for the wind", **self.recut})

    def summary(self, ctx):
        s = super().summary(ctx)
        over = []
        for tid, tk in ctx.tasks.items():                   # flights flown in the risen wind
            flown = [(d, a, b) for d in ctx.drones for (a, b_, c) in [(f[0], f[1], f[2]) for f in d.flown]
                     if a == tid for b in [b_]]
            if not flown:
                continue
            start = flown[0][2]
            if self.t_rise is not None and start >= self.t_rise + 20.0:     # after the wind has fully risen
                e = energy_of(tk["points"], self.scale, self.w1)
                if e > BATTERY * (1 - RESERVE) + 1e-6:
                    over.append({"flight": tk["name"], "energy": round(e, 1)})
        s.update({"wind_end_mps": [float(c) for c in self.w1], "rise_s": self.t_rise,
                  "estimates": {int(d): [round(float(c), 3) for c in e] for d, e in self.est.items()},
                  "recut": self.recut, "flights_into_reserve": over})
        return s


class Battery(Scenario):
    name = "battery"

    def __init__(self, smart=True, bad_drone=1, capacity=0.5, **kw):
        super().__init__(smart, **kw)
        self.bad, self.cap = bad_drone, capacity * BATTERY
        self.level, self.done, self.landed_at, self.trigger = None, False, None, None

    def on_shared(self, ctx, t):
        super().on_shared(ctx, t)
        self.level = self.cap

    def on_landed(self, ctx, dr, t):
        if dr.i == self.bad:
            self.level = self.cap                            # swapped for another tired battery
        return t + au.SWAP

    def step(self, ctx, t):
        if self.level is None or self.done or self.bad >= ctx.k:
            return
        dr = ctx.drones[self.bad]
        if dr.pilot is None or not isinstance(dr.task, int) or not dr.alive:
            return
        tk = ctx.tasks[dr.task]
        e_task = energy_of(tk["points"], self.scale)
        self.level -= e_task / max(ctx.dur[dr.task][dr.i], 1.0) * DT
        p = ctx.pos[self.bad]
        home = math.dist(p[:2], dr.pad) / self.scale * 1.15 + 4.0   # straight back, 15% margin, landing
        if self.smart:
            stop = self.level <= home + 0.05 * self.cap        # point of no return
        else:
            stop = self.level <= RESERVE * self.cap            # fixed 20% reserve
        if stop:
            self.done = True
            go_home = self.level >= home
            self.trigger = {"t": round(t, 1), "level": round(self.level, 1), "needed_home": round(home, 1),
                            "photographed_by_drone": sum(1 for n, d in ctx.owner.items() if d == self.bad)}
            ctx.fault(dr, t, p)                              # its unfinished work goes to auction (case 15)
            if not go_home:                                  # land on the nearest free hexagon instead
                spot = self.graph.xy[self.graph.nearest(p[:2])]
                lp = au.return_pilot(p, spot, dr.alt, ctx.speed)
                dr.pilot, self.landed_at = lp, spot
            self.trigger["action"] = "returned to its pad" if go_home else "landed on the nearest free hexagon"
            self.log.append({"what": f"drone {self.bad + 1} stops: {self.trigger['action']}", **self.trigger})

    def summary(self, ctx):
        s = super().summary(ctx)
        s.update({"capacity": self.cap, "policy": "point of no return" if self.smart else "fixed 20% reserve",
                  "trigger": self.trigger, "landed_at": self.landed_at})
        return s


class Hotspots(Scenario):
    name = "hotspots"

    def __init__(self, smart=True, patches=3, size=5, **kw):
        super().__init__(smart, **kw)
        self.n, self.size = patches, size
        self.spots, self.t_done, self.flight = [], None, None

    def on_shared(self, ctx, t):
        super().on_shared(ctx, t)
        photo = sorted(ctx.all_hexes)
        rng = np.random.default_rng(3)
        seeds = [photo[int(rng.integers(len(photo)))]]
        while len(seeds) < self.n:                           # spread out: farthest from the others
            seeds.append(max(photo, key=lambda n: min(math.dist(self.graph.xy[n], self.graph.xy[s]) for s in seeds)))
        for s in seeds:
            near = sorted(photo, key=lambda n: math.dist(self.graph.xy[n], self.graph.xy[s]))[:self.size]
            self.spots.append(near)
        self.all = {n for p in self.spots for n in p}
        self.log.append({"t": round(t, 1), "what": f"{self.n} hotspots marked, {len(self.all)} hexagons"})
        if not self.smart:
            return
        for tk in ctx.tasks.values():                         # the regular flights pass over them
            tk["points"] = [(x, y, h and n not in self.all) for (x, y, h), n in zip(tk["points"], tk["nodes"])]
        scout = ctx.drones[0]
        start = self.graph.nearest(ctx.pos[0][:2] if ctx.pos is not None else ctx.tasks[0]["points"][0][:2])
        order, cur, left = [], start, list(self.spots)
        while left:                                          # nearest patch next, its hexagons in a short loop
            nxt = min(left, key=lambda p: min(math.dist(self.graph.xy[cur], self.graph.xy[n]) for n in p))
            left.remove(nxt)
            rest = list(nxt)
            while rest:
                m = min(rest, key=lambda n: math.dist(self.graph.xy[cur], self.graph.xy[n]))
                order.append(m)
                rest.remove(m)
                cur = m
        base = self.graph.nearest(ctx.tasks[0]["points"][0][:2])
        rp, rn = route_points(self.graph, order, self.all, start=base, end=base)
        tid = ctx.new_task("hotspot flight", rp, rn)
        alive = [d.i for d in ctx.drones if d.alive]
        free = {d: ctx.projected_free(d, t) for d in alive}
        bids = {d: free[d] + ctx.dur[tid][d] for d in alive}
        win = min(bids, key=bids.get)
        ctx.add_messages(len(alive) * (len(alive) - 1))
        ctx.drones[win].queue.insert(0, tid)                # first in its queue: hotspots before anything else
        self.flight = {"task": tid, "drone": win + 1, "hexagons": len(self.all)}
        self.log.append({"t": round(t, 1), "what": f"hotspot flight won by drone {win + 1}"})

    def step(self, ctx, t):
        if self.spots and self.t_done is None and self.all <= ctx.visited:
            self.t_done = t
            self.log.append({"t": round(t, 1), "what": "every hotspot photographed"})
        if ctx.live_map is not None and self.spots and not getattr(ctx.live_map, "markers", None):
            ctx.live_map.markers = [(*np.mean([self.graph.xy[n] for n in p], axis=0), 0.9, (0, 120, 230), "hotspot")
                                    for p in self.spots]

    def summary(self, ctx):
        s = super().summary(ctx)
        s.update({"hotspots": [[int(n) for n in p] for p in self.spots], "flight": self.flight,
                  "all_hotspots_photographed_s": self.t_done})
        return s


SCENARIOS = {"tractor": Tractor, "radio": Radio, "charger": Charger, "wind": Wind, "battery": Battery,
             "hotspots": Hotspots}
DEFAULT_DRONES = {"tractor": 3, "radio": 4, "charger": 5, "wind": 3, "battery": 3, "hotspots": 3, "dusk": 2}


# --------------------------------------------------------------------------- dusk (photo and segmentation)

def dusk(img, light=0.45, tint=(1.0, 0.78, 0.55), noise=6.0, seed=0, glare=None):
    """Dim, orange evening light on a photo: per-channel gain, a little haze and sensor noise. With the sun
    low, a camera facing it also gets glare: a bright washed-out patch at `glare` = (u, v, radius) in pixels."""
    rng = np.random.default_rng(seed)
    a = img.astype(float) * light * np.array(tint) + 18.0
    if glare is not None:
        h, w = img.shape[:2]
        yy, xx = np.mgrid[0:h, 0:w]
        g = np.exp(-(((xx - glare[0]) ** 2 + (yy - glare[1]) ** 2) / (2 * glare[2] ** 2)))[..., None]
        a = a * (1 - 0.85 * g) + 250.0 * 0.85 * g
    a += rng.normal(0, noise, a.shape)
    return np.clip(a, 0, 255).astype(np.uint8)


def fuse(photos, calib, scale, m_per_px=0.03):
    """Merge several drones' overview photos on one grid in metres. Each photo's no-go and fence pixels count
    only where that photo has no glare. A spot glared in every photo counts as no-go (unknown: keep away)."""
    import plan_onsite as po
    a = max(abs(c) for xy in calib.values() for c in xy)
    n = int(math.ceil(2 * a / m_per_px))
    A = np.array([[m_per_px, 0.0, -a], [0.0, -m_per_px, a]])  # grid pixel -> metres (row 0 at the top)
    cols, rows = np.meshgrid(np.arange(n), np.arange(n))
    wx, wy = po.apply(A, cols.astype(float), rows.astype(float))
    red, blue, seen = np.zeros((n, n), bool), np.zeros((n, n), bool), np.zeros((n, n), bool)
    for masks, Ap in photos:
        u, v = po.apply(po.inverse(Ap), wx, wy)
        ui, vi = np.round(u).astype(int), np.round(v).astype(int)
        h, w = masks["red"].shape
        ok = (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h)
        good = np.zeros((n, n), bool)
        good[ok] = ~masks["glare"][vi[ok], ui[ok]]
        r_, b_ = np.zeros((n, n), bool), np.zeros((n, n), bool)
        r_[ok], b_[ok] = masks["red"][vi[ok], ui[ok]], masks["blue"][vi[ok], ui[ok]]
        red |= r_ & good
        blue |= b_ & good
        seen |= good
    red |= ~seen                                          # glared everywhere: unknown, so no-go
    return po.inputs_from_masks({"red": red, "blue": blue}, A, scale)


def run_dusk(field, scale, out):
    """Segmentation at dusk, with the low sun glaring into one camera: one drone's photo against two drones'
    photos (taken from opposite sides, so the glare falls in different places) merged."""
    import plan_onsite as po
    import field_scene as fs
    calib = fs.calibration_points(field, scale)
    rows = []
    for light, glare in ((1.0, False), (0.45, False), (0.3, False), (0.45, True), (0.3, True)):
        res = {}
        inps = []
        for seed in (0, 1):
            img = po.render_overview(field, scale, seed=5 + seed)
            h, w = img.shape[:2]
            g = ((0.3 if seed == 0 else 0.7) * w, (0.35 if seed == 0 else 0.65) * h, 0.16 * w) if glare else None
            img = dusk(img, light=light, seed=seed, glare=g) if (light < 1.0 or glare) else img
            if seed == 0:
                import cv2
                cv2.imwrite(os.path.join(out, f"{field}_dusk_{light:.2f}{'_glare' if glare else ''}.jpg"),
                            img[:, :, ::-1])
            try:
                inps.append(po.photo_masks(img, calib))
            except SystemExit:
                inps.append(None)
        for mode, use in (("one drone", inps[:1]), ("two drones merged", inps)):
            ok = [i for i in use if i is not None]
            try:
                if not ok:
                    raise SystemExit("no photo")
                inp = po.inputs_from_masks(*ok[0], scale) if len(ok) == 1 else fuse(ok, calib, scale)
            except (SystemExit, ValueError, IndexError) as e:
                res[mode] = {"found": 0, "fence_iou": 0.0, "error": str(e)[:60]}
                continue
            c = po.check(field, scale, inp)
            res[mode] = {"found": c.get("nogo_blocks_found"), "total": c.get("nogo_blocks"),
                         "buildings": c.get("buildings_found"), "fence_iou": c.get("fence_iou")}
        rows.append({"light": light, "glare": glare, **res})
        print(f"  light {light:.2f}{' with glare' if glare else ''}: one drone {res['one drone']}, "
              f"two merged {res['two drones merged']}")
    return rows


# --------------------------------------------------------------------------- running

def fly(name, smart, field, k, backend, a, out, plan=None):
    cls = SCENARIOS[name]
    sc = cls(smart=smart, **({"radio_range": a.radio_range} if name == "radio" else {}),
             **({"chargers": a.chargers, "ratio": a.ratio} if name == "charger" else {}))
    import field_scene as fs
    times = au.Times(a.speed, a.hover)
    alts = [co.ALT0 + co.DALT * d for d in range(k)]
    live = lmap = None
    start = None
    if backend == "kinematic":
        plan = plan or au.load_plan(field)
        base = plan["missions"][0]["points"][0][:2]
        pads = co.pads_for(base, k)
        fleet = au.make_fleet(backend, field, a.scale, pads, a.camera, a.time_scale)
        survey, height = True, plan.get("survey_altitude_m") or 16.0
    else:
        import plan_onsite as po
        pads = fs.clear_pads(field, a.scale, co.pads_for((0.0, 0.0), k))
        fleet = au.make_fleet(backend, field, a.scale, pads, a.camera, a.time_scale)
        fs.place_calibration(fleet.qlabs, field, a.scale)
        live = au.LiveView(fleet, a.live) if a.live != "none" else None
        po.TRACE.clear()
        plan, start = au.onsite_plan(fleet, field, a.scale, pads, out, live, show_plan=a.plan_view != "off")
        survey, height = False, plan["survey_altitude_m"]
    tasks = au.make_tasks(plan)
    sc.setup(plan, tasks, k, field, a.scale)
    if backend != "kinematic" and a.live_map != "off":
        import live_map as lm
        hexes = {n: p[:2] for t_ in tasks for n, p in zip(t_["nodes"], t_["points"]) if p[2]}
        lmap = lm.LiveMap(field, a.scale, hexes, plan.get("placement", {}).get("rotation", 0.0), pads=pads,
                          title=f"Live map: scenario {name}, {k} drones", nogo=plan.get("nogo_m", []),
                          skipped=plan.get("skipped_m", []))
    r = au.run(fleet, plan, tasks, "zones+auction", k, pads, alts, times, a.speed, a.hover, fail=sc.fail(k),
               fail_at=0.4, survey=survey, survey_height=height, start=start, live=live, live_map=lmap,
               scenario=sc)
    if live is not None:
        live.close()
    if lmap is not None:
        lmap.save(os.path.join(out, f"{field}_{name}_live_map.png"))
        lmap.close()
    r.update({"field": field, "scenario_name": name, "smart": smart, "plan_source": plan.get("source")})
    return r, plan


def headline(name, r):
    s = r["scenario"] or {}
    base = f"{r['time_s'] / 60:5.1f} min, {r['visited']}/{r['hexagons']} hexagons, {r['messages']} messages"
    extra = ""
    if name == "tractor":
        extra = (f", {s.get('photos_with_tractor')} photos with the tractor in them, "
                 f"{s.get('seconds_low_over_tractor')} s low over it, "
                 f"{s.get('skipped_then_revisited')} hexagons skipped then revisited")
    elif name == "radio":
        extra = f", all know after {s.get('all_know_after_s')} s, shared out after {s.get('assigned_after_s')} s"
    elif name == "charger":
        extra = f", waiting for the charger {s.get('waiting_s', 0) / 60:.1f} min"
    elif name == "wind":
        extra = f", {len(s.get('flights_into_reserve', []))} flights into the reserve, re-cut {s.get('recut')}"
    elif name == "battery":
        tr = s.get("trigger") or {}
        extra = f", stopped at {tr.get('level')} units: {tr.get('action')}"
    elif name == "hotspots":
        t = s.get("all_hotspots_photographed_s")
        extra = f", hotspots done after {t / 60:.1f} min" if t else ", hotspots not all photographed"
    return base + extra + f", collisions {r['collisions']}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", choices=list(SCENARIOS) + ["dusk", "all"], default="all")
    ap.add_argument("--backend", choices=["kinematic", "qlabs", "qlabs-shape"], default="kinematic")
    ap.add_argument("--field", choices=["test_field", "real_field", "both"], default="test_field")
    ap.add_argument("--drones", type=int, default=0, help="0: each scenario's own number")
    ap.add_argument("--radio-range", type=float, default=3.0)
    ap.add_argument("--chargers", type=int, default=1)
    ap.add_argument("--ratio", type=float, default=1.0, help="full charge time / flying a full battery empty")
    ap.add_argument("--scale", type=float, default=SCALE)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--hover", type=float, default=1.0)
    ap.add_argument("--camera", choices=["trailing", "overhead"], default="trailing")
    ap.add_argument("--time-scale", type=float, default=1.0)
    ap.add_argument("--live", choices=["downward", "front", "none"], default="downward")
    ap.add_argument("--live-map", choices=["on", "off"], default="on")
    ap.add_argument("--plan-view", choices=["on", "off"], default="on")
    ap.add_argument("--fence-clearance", type=float, default=0.3,
                    help="a hexagon centre closer than this to the fence (m) counts as no-go")
    a = ap.parse_args()
    import plan_onsite as po
    po.FENCE_CLEARANCE_M = a.fence_clearance
    out = os.path.join(HERE, "out", "kinematic" if a.backend == "kinematic" else "qlabs")
    os.makedirs(out, exist_ok=True)
    fields = ["test_field", "real_field"] if a.field == "both" else [a.field]
    names = list(SCENARIOS) + ["dusk"] if a.scenario == "all" else [a.scenario]
    results = {}
    for field in fields:
        for name in names:
            if name == "dusk":
                print(f"{field} dusk")
                results[f"{field}_dusk"] = run_dusk(field, a.scale, out)
                continue
            k = a.drones or DEFAULT_DRONES[name]
            modes = [False, True] if a.backend == "kinematic" else [True]
            for smart in modes:
                r, _ = fly(name, smart, field, k, a.backend, a, out)
                tag = "coordinated" if smart else "baseline"
                print(f"{field} {name:8s} {k} drones {tag:11s}: {headline(name, r)}")
                key = f"{field}_{name}_{tag}"
                results[key] = {kk: v for kk, v in r.items() if kk not in ("log",)}
                with open(os.path.join(out, f"{key}.json"), "w") as f:
                    json.dump(r, f)
    path = os.path.join(out, "summary.json")
    summary = json.load(open(path)) if os.path.exists(path) else {}     # keep the other scenarios' results
    summary.update({k_: (v if isinstance(v, list) else {kk: vv for kk, vv in v.items()
                                                        if kk in ("time_s", "visited", "hexagons", "messages",
                                                                  "collisions", "too_close_s", "scenario")})
                    for k_, v in results.items()})
    with open(path, "w") as f:
        json.dump(summary, f, indent=1, default=str)


if __name__ == "__main__":
    main()
