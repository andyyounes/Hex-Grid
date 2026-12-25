"""
Case 23: wind as an asymmetric TSP (as in Alyassi et al. 2023).

In a steady wind, flying from hexagon a to b no longer costs the same as b to a. A leg of length L flown at
ground speed v against an air flow w needs airspeed |v u - w|, and power grows roughly with its square, so
(as in case 17)

    c(a -> b) = L * (|v u - w| / v)^2          (asymmetric: c(a -> b) != c(b -> a) when w != 0)
    E(tour)   = sum of c over the legs + beta * total turning        (beta = 2, as in case 4)

Legs between hexagons that aren't neighbours follow the cheapest path in the wind over the hexagon graph
(Dijkstra on the directed costs), so a drone may take a different way back than out.

Compared, for winds of 0.3 and 0.5 m/s (drone ground speed 1 m/s) from 8 directions, on both fields:
  case 4 tour         the lowest-energy tour planned with no wind, flown as it is
  reversed            the same loop flown the other way round (free to try)
  ATSP search         2-opt and Or-opt on the asymmetric costs, from both of the above, keep the better
Each tour is then cut into battery flights (250 units, 20% reserve kept) with the wind's costs.

Finding: with this power model the wind's effect on a closed loop doesn't depend on the order at all.
L * |u - w|^2 = L * (1 + |w|^2) - 2 w . (L u), and the sum of L u over a closed loop is the loop's net
displacement, zero. So every closed tour (and every flight, which starts and ends at the base) costs
(1 + |w|^2) times its no-wind leg cost, whatever the wind's direction. Planning the order for the wind gains
nothing; the wind matters through the battery split (more flights).

Run from the repository root:  python cases/23_wind_atsp/wind_atsp.py
"""
import json
import math
import os
import sys

import numpy as np
import heapq

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
CASES = {"test_field": "01_test_field", "real_field": "02_real_field"}
SCALE = 0.25          # metres per field unit (QLabs)
BETA = 2.0
BATTERY, RESERVE = 250.0, 0.2


def load(field):
    with open(os.path.join(ROOT, "cases", CASES[field], "results.json")) as f:
        d = json.load(f)
    x, y = np.array(d["nodes"]["x"]), np.array(d["nodes"]["y"])
    flights = d["results"]["emergency"]["flights_reserve_20"]
    base = flights[0]["order"][0]
    tour = [base]
    for fl in flights:                                       # the lowest-energy tour, as cut by case 4
        tour += [n for n in fl["order"] if n != base and n not in tour]
    return x, y, [tuple(e) for e in d["edges"]], tour, base


def costs(x, y, edges, wind):
    """All-pairs cheapest cost in the wind, and the predecessors to rebuild each path."""
    n = len(x)
    w = np.array(wind, float)
    rows, cols, vals = [], [], []
    for a, b in edges:
        for p, q in ((a, b), (b, a)):
            d = np.array([x[q] - x[p], y[q] - y[p]])
            L = float(np.linalg.norm(d))
            u = d / L
            air = float(np.linalg.norm(u - w))               # v = 1 m/s
            rows.append(p)
            cols.append(q)
            vals.append(L * air * air)
    adj = [[] for _ in range(n)]
    for p, q, c in zip(rows, cols, vals):
        adj[p].append((q, c))
    C = np.full((n, n), np.inf)
    pred = np.full((n, n), -1, int)
    for src in range(n):                                     # Dijkstra from every hexagon
        dist = C[src]
        dist[src] = 0.0
        heap = [(0.0, src)]
        while heap:
            dd, u = heapq.heappop(heap)
            if dd > dist[u]:
                continue
            for v, c in adj[u]:
                if dd + c < dist[v]:
                    dist[v] = dd + c
                    pred[src, v] = u
                    heapq.heappush(heap, (dd + c, v))
    return C, pred


def path(pred, a, b):
    out = [b]
    while out[-1] != a:
        out.append(pred[a, out[-1]])
    return out[::-1]


def energy(tour, C, pred, x, y, closed=True):
    """Leg costs in the wind plus beta * turning along the flown path (turns at every hexagon on the way)."""
    seq = tour + [tour[0]] if closed else tour
    route = [seq[0]]
    e = 0.0
    for a, b in zip(seq, seq[1:]):
        e += C[a, b]
        route += path(pred, a, b)[1:]
    turn = 0.0
    for i in range(1, len(route) - 1):
        u = np.array([x[route[i]] - x[route[i - 1]], y[route[i]] - y[route[i - 1]]])
        v = np.array([x[route[i + 1]] - x[route[i]], y[route[i + 1]] - y[route[i]]])
        if np.linalg.norm(u) > 1e-9 and np.linalg.norm(v) > 1e-9:
            turn += math.acos(np.clip(u @ v / np.linalg.norm(u) / np.linalg.norm(v), -1, 1))
    return e + BETA * turn


def atsp_search(tour, C, rounds=30):
    """2-opt with exact asymmetric costs (prefix sums for reversed segments) and Or-opt moves of 1-3 stops."""
    t = list(tour)
    n = len(t)

    def length(tt):
        return sum(C[tt[i], tt[(i + 1) % n]] for i in range(n))

    for _ in range(rounds):
        improved = False
        # 2-opt: reverse t[i..k]
        arr = np.array(t + [t[0]])
        fwd = np.concatenate([[0.0], np.cumsum(C[arr[:-1], arr[1:]])])
        bwd = np.concatenate([[0.0], np.cumsum(C[arr[1:], arr[:-1]])])
        best = (0.0, None)
        T = np.array(t)
        for i in range(1, n - 1):
            ks = np.arange(i + 1, n)
            a = T[i - 1]
            nb = T[(ks + 1) % n]
            old = C[a, T[i]] + (fwd[ks] - fwd[i]) + C[T[ks], nb]
            new = C[a, T[ks]] + (bwd[ks] - bwd[i]) + C[T[i], nb]
            dlt = new - old
            j = int(np.argmin(dlt))
            if dlt[j] < best[0] - 1e-9:
                best = (float(dlt[j]), (i, int(ks[j])))
        if best[1]:
            i, k = best[1]
            t[i:k + 1] = t[i:k + 1][::-1]
            improved = True
        # Or-opt: move a run of 1-3 stops elsewhere, keeping its direction
        for s in (1, 2, 3):
            i = 1
            while i + s <= n - 1:
                seg = t[i:i + s]
                p, q = t[i - 1], t[(i + s) % n]
                gain = C[p, seg[0]] + C[seg[-1], q] - C[p, q]
                rest = t[:i] + t[i + s:]
                R = np.array(rest)
                Rn = np.roll(R, -1)
                d = C[R, seg[0]] + C[seg[-1], Rn] - C[R, Rn] - gain
                j = int(np.argmin(d))
                bestj = j if d[j] < -1e-9 else None
                if bestj is not None:
                    t = rest[:bestj + 1] + seg + rest[bestj + 1:]
                    improved = True
                i += 1
        if not improved:
            break
    # keep the base first
    return t, length(t)


def flights(tour, C, base, x, y, pred):
    """Cut the tour into battery flights: base -> stops -> base, each within the battery minus the reserve."""
    limit = BATTERY * (1 - RESERVE)
    out, cur = [], []
    for s in tour[1:]:
        trial = cur + [s]
        if energy([base] + trial, C, pred, x, y) > limit and cur:
            out.append(cur)
            cur = [s]
        else:
            cur = trial
    if cur:
        out.append(cur)
    return out


def main():
    res = {}
    for field in CASES:
        x, y, edges, tour, base = load(field)
        C0, _ = costs(x, y, edges, (0.0, 0.0))
        dropped = [n for n in tour if not np.isfinite(C0[base, n])]
        tour = [n for n in tour if np.isfinite(C0[base, n])]
        _, P0 = costs(x, y, edges, (0.0, 0.0))
        calm = None                                           # the same search with no wind, as a control
        for init in (tour, [tour[0]] + tour[1:][::-1]):
            t, _ = atsp_search(init, C0)
            b = t.index(base)
            t = t[b:] + t[:b]
            e = energy(t, C0, P0, x, y)
            if calm is None or e < calm[0]:
                calm = (e, t)
        rows = []
        for speed in (0.3, 0.5):
            for deg in range(0, 360, 45):
                wind = (speed * math.cos(math.radians(deg)), speed * math.sin(math.radians(deg)))
                C, pred = costs(x, y, edges, wind)
                start = [n for n in tour if np.isfinite(C[base, n]) and np.isfinite(C[n, base])]
                rev = [tour[0]] + tour[1:][::-1]
                e0 = energy(start, C, pred, x, y)
                e1 = energy(rev, C, pred, x, y)
                best_tour, best_e = None, None
                for init in (start, rev):
                    t, _ = atsp_search(init, C)
                    b = t.index(base)
                    t = t[b:] + t[:b]
                    e = energy(t, C, pred, x, y)
                    if best_e is None or e < best_e:
                        best_tour, best_e = t, e
                calm_e = min(energy(calm[1], C, pred, x, y),
                             energy([calm[1][0]] + calm[1][1:][::-1], C, pred, x, y))
                f0 = len(flights(start, C, base, x, y, pred))
                f1 = len(flights(rev, C, base, x, y, pred))
                f2 = len(flights(best_tour, C, base, x, y, pred))
                row = {"wind_mps": speed, "from_deg": deg, "case4": round(e0, 1), "reversed": round(e1, 1),
                       "atsp": round(best_e, 1), "calm_search": round(calm_e, 1), "flights_case4": f0, "flights_reversed": f1, "flights_atsp": f2}
                row = {k_: (float(v_) if isinstance(v_, np.floating) else v_) for k_, v_ in row.items()}
                rows.append(row)
                print(field, row, flush=True)
        Cn, predn = costs(x, y, edges, (0.0, 0.0))
        res[field] = {"calm_search_no_wind": round(calm[0], 1), "stops": len(tour), "not_reachable_over_the_graph": len(dropped),"no_wind_energy": round(energy(tour, Cn, predn, x, y), 1),
                      "no_wind_flights": len(flights(tour, Cn, base, x, y, predn)), "runs": rows}
    with open(os.path.join(HERE, "results.json"), "w") as f:
        json.dump(res, f, indent=1)
    draw(res)


def draw(res):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    os.makedirs(os.path.join(HERE, "charts"), exist_ok=True)
    for field, r in res.items():
        fig, axes = plt.subplots(1, 2, figsize=(10, 3.8))
        for ax, speed in zip(axes, (0.3, 0.5)):
            runs = [q for q in r["runs"] if q["wind_mps"] == speed]
            degs = [q["from_deg"] for q in runs]
            for key, lab, c in (("case4", "case 4 tour (planned with no wind)", "#888888"),
                                ("reversed", "same loop, flown the other way", "#e0a030"),
                                ("calm_search", "same search with no wind, flown in the wind", "#9b59b6"),
                                ("atsp", "asymmetric TSP search in the wind", "#2ba39a")):
                ax.plot(degs, [q[key] for q in runs], "o-", color=c, label=lab)
            ax.axhline(r["no_wind_energy"], ls="--", color="#bbbbbb", label="no wind")
            ax.set_xlabel("wind direction (degrees)")
            ax.set_ylabel("tour energy")
            ax.set_title(f"wind {speed} m/s", fontsize=9)
            ax.set_xticks(range(0, 360, 45))
        axes[0].legend(fontsize=7)
        fig.suptitle(f"{field.replace('_', ' ').capitalize()}: planning the tour for the wind", fontsize=10)
        fig.tight_layout()
        fig.savefig(os.path.join(HERE, "charts", f"{field}_wind_atsp.png"), dpi=130)
        plt.close(fig)


if __name__ == "__main__":
    main()
