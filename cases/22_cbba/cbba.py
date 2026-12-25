"""
Case 22: full CBBA with bundles, against the one-flight-per-round auction of case 15.

Case 15's auction gives out one flight per round: every drone bids, the lowest bid wins, and the round repeats
until all flights are taken. That needs every drone to hear every other drone (it is what CBBA reaches when all
drones are in radio range). Here every drone instead builds a bundle of several flights at once, and the drones
agree on who flies what by talking only to the drones in radio range (Choi, Brunet and How, 2009):

  Bundle building  each drone adds, one at a time, the flight that raises its own score most, at the best place
                   in its queue, as long as its bid beats the best bid it knows of.
  Consensus        each drone sends its neighbours, for every flight, the best bid it knows, who made it and when
                   it last heard from each drone. The rules of Choi et al. (Table 1) decide whom to believe.
                   A drone that is outbid on a flight drops that flight and every flight after it in its bundle.
  Repeat until no drone changes anything.

Score: a flight finished at time T earns exp(-T / tau) (time-discounted reward, as in Choi et al.), so drones
prefer to finish early and share the work. tau is the time one drone would need for all flights over the fleet.

Compared, on both fields, with 3, 4 and 6 drones:
  pads together  every pad in the ring around the base (as in cases 13-15): every drone hears every other
  pads spread    the pads around the edge of the field, and each drone's radio reaches only its two neighbours,
                 so the one-per-round auction can't run, and CBBA reaches agreement hop by hop
  failure        one drone drops out after its first flight; the others re-run CBBA on what is left

Run from the repository root:  python cases/22_cbba/cbba.py
"""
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
import field_scene as fs  # noqa: E402

SWAP = co.SWAP
SCALE = 0.25


# --------------------------------------------------------------------------- the CBBA

class Agent:
    def __init__(self, i, n_tasks, n_agents, L):
        self.i, self.L = i, L
        self.bundle, self.path = [], []
        self.y = np.zeros(n_tasks)                  # best bid known for each flight
        self.z = -np.ones(n_tasks, int)             # who made it (-1: nobody)
        self.s = np.zeros(n_agents)                 # when it last heard from each drone (round number)

    def path_score(self, path, dur, tau):
        t, score = 0.0, 0.0
        for j in path:
            t += dur[j][self.i]
            score += math.exp(-t / tau)
            t += SWAP
        return score

    def build(self, dur, tau):
        """Phase 1: add flights to the bundle while a bid can still win."""
        changed = False
        while len(self.bundle) < self.L:
            base = self.path_score(self.path, dur, tau)
            best = None
            for j in range(len(self.y)):
                if j in self.path:
                    continue
                gain, pos = -1, None
                for p in range(len(self.path) + 1):
                    g = self.path_score(self.path[:p] + [j] + self.path[p:], dur, tau) - base
                    if g > gain:
                        gain, pos = g, p
                beats = gain > self.y[j] + 1e-12 or (abs(gain - self.y[j]) <= 1e-12 and self.i < self.z[j])
                if beats and (best is None or gain > best[0]):
                    best = (gain, j, pos)
            if best is None:
                break
            gain, j, pos = best
            self.bundle.append(j)
            self.path.insert(pos, j)
            self.y[j], self.z[j] = gain, self.i
            changed = True
        return changed

    def drop_from(self, j):
        """Outbid on flight j: drop it and everything added after it."""
        k = self.bundle.index(j)
        for jj in self.bundle[k + 1:]:
            if self.z[jj] == self.i:
                self.y[jj], self.z[jj] = 0.0, -1
        for jj in self.bundle[k:]:
            self.path.remove(jj)
        self.bundle = self.bundle[:k]


def consensus(agents, links, rnd):
    """Phase 2: one round of messages along the radio links (Choi et al. 2009, Table 1)."""
    snap = [(a.y.copy(), a.z.copy(), a.s.copy()) for a in agents]
    messages = 0
    for i, a in enumerate(agents):
        a.s[i] = rnd
        for k in links[i]:
            messages += 1
            yk, zk, sk = snap[k]
            for j in range(len(a.y)):
                update, reset = False, False
                zi, zkj = a.z[j], zk[j]
                higher = yk[j] > a.y[j] + 1e-12 or (abs(yk[j] - a.y[j]) <= 1e-12 and 0 <= zkj < zi)
                if zkj == k:
                    if zi == i:
                        update = higher
                    elif zi == k or zi == -1:
                        update = True
                    else:
                        update = sk[zi] > a.s[zi] or higher
                elif zkj == i:
                    if zi == i:
                        pass
                    elif zi == k:
                        reset = True
                    elif zi >= 0:
                        reset = sk[zi] > a.s[zi]
                elif zkj >= 0:
                    m = zkj
                    if zi == i:
                        update = sk[m] > a.s[m] and higher
                    elif zi == k:
                        update = True
                    elif zi == m:
                        update = sk[m] > a.s[m]
                    elif zi >= 0:
                        update = (sk[m] > a.s[m] and sk[zi] > a.s[zi]) or (sk[m] > a.s[m] and higher)
                    else:
                        update = sk[m] > a.s[m]
                else:
                    if zi == k:
                        update = True
                    elif zi >= 0 and zi != i:
                        reset = sk[zi] > a.s[zi]
                was_mine = zi == i
                if update:
                    a.y[j], a.z[j] = yk[j], zkj
                elif reset:
                    a.y[j], a.z[j] = 0.0, -1
                if was_mine and a.z[j] != i and j in a.bundle:
                    a.drop_from(j)
            a.s = np.maximum(a.s, sk)
            a.s[k] = rnd
    return messages


def cbba(dur, k, links, L=None, max_rounds=200):
    n = len(dur)
    L = L or n
    tau = sum(min(dur[j]) + SWAP for j in range(n)) / k
    agents = [Agent(i, n, k, L) for i in range(k)]
    messages, rnd, stable = 0, 0, 0
    while rnd < max_rounds:
        rnd += 1
        before = [list(a.path) for a in agents]
        for a in agents:
            a.build(dur, tau)
        messages += consensus(agents, links, rnd)
        after = [list(a.path) for a in agents]
        same_view = all((agents[0].z == a.z).all() for a in agents)
        stable = stable + 1 if after == before and same_view else 0
        if stable >= 2:
            break
    owner = {}
    for a in agents:
        for j in a.path:
            owner.setdefault(j, a.i)
    queues = [list(a.path) for a in agents]
    conflicts = sum(1 for j in range(n) if sum(j in q for q in queues) != 1)
    return queues, messages, rnd, conflicts


def greedy_auction(dur, k):
    """Case 15's auction: one flight per round, every drone hears every other."""
    tasks = list(range(len(dur)))
    won, messages, free = au.auction(tasks, list(range(k)), {d: 0.0 for d in range(k)},
                                     {t: {d: dur[t][d] for d in range(k)} for t in tasks})
    queues = [[] for _ in range(k)]
    for t, d in sorted(won.items(), key=lambda kv: kv[0]):
        queues[d].append(t)
    return queues, messages, len(tasks)


def makespan(queues, dur):
    ends = []
    for d, q in enumerate(queues):
        t = sum(dur[j][d] for j in q) + SWAP * max(0, len(q) - 1)
        ends.append(t)
    return max(ends), sum(sum(dur[j][d] for j in q) for d, q in enumerate(queues))


def best_makespan(dur, k, limit=2_000_000):
    """The best possible mission time, by trying every split (only for small cases)."""
    import itertools
    n = len(dur)
    if k ** n > limit:
        return None
    best = None
    for assign in itertools.product(range(k), repeat=n):
        ends = [0.0] * k
        cnt = [0] * k
        for j, d in enumerate(assign):
            ends[d] += dur[j][d]
            cnt[d] += 1
        m = max(e + SWAP * max(0, c - 1) for e, c in zip(ends, cnt))
        best = m if best is None or m < best else best
    return round(best, 1)


def links_for(pads, radio):
    k = len(pads)
    return [[m for m in range(k) if m != i and math.dist(pads[i], pads[m]) <= radio] for i in range(k)]


def connected(links):
    seen, stack = {0}, [0]
    while stack:
        for m in links[stack.pop()]:
            if m not in seen:
                seen.add(m)
                stack.append(m)
    return len(seen) == len(links)


def spread_pads(field, k):
    edges, cells, r = fs.field_geometry(field, SCALE)
    xs = [e[0][0] for e in edges]
    ys = [e[0][1] for e in edges]
    cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
    rad = 0.75 * min(max(xs) - min(xs), max(ys) - min(ys)) / 2
    pads = [(cx + rad * math.cos(2 * math.pi * i / k + 0.3), cy + rad * math.sin(2 * math.pi * i / k + 0.3))
            for i in range(k)]
    return fs.clear_pads(field, SCALE, pads)


def main():
    times = au.Times(1.0, 1.0)
    out = {}
    for field in ("test_field", "real_field"):
        plan = au.load_plan(field)
        tasks = au.make_tasks(plan)
        base = plan["missions"][0]["points"][0][:2]
        for k in (3, 4, 6):
            alts = [co.ALT0 + co.DALT * d for d in range(k)]
            for layout in ("together", "spread"):
                pads = co.pads_for(base, k) if layout == "together" else spread_pads(field, k)
                if layout == "together":
                    pads = fs.clear_pads(field, SCALE, pads)
                dur = [[times(t, pads[d], alts[d]) for d in range(k)] for t in tasks]
                # spread pads: the radio reaches only the two neighbouring pads, so news travels hop by hop
                ring = max(math.dist(pads[d], pads[(d + 1) % k]) for d in range(k))
                radio = 1e9 if layout == "together" else 1.05 * ring
                if layout == "spread":
                    row_radio = round(radio, 2)
                links = links_for(pads, radio)
                row = {"pads": [list(map(float, p)) for p in pads], "radio_m": None if layout == "together" else row_radio,
                       "links": sum(len(l) for l in links) // 2, "connected": connected(links)}
                t0 = time.perf_counter()
                q, msg, rnd, conf = cbba(dur, k, links)
                row["cbba"] = {"makespan_s": round(makespan(q, dur)[0], 1), "flying_s": round(makespan(q, dur)[1], 1),
                               "messages": msg, "rounds": rnd, "conflicts": conf, "queues": q,
                               "seconds": round(time.perf_counter() - t0, 3)}
                row["best_possible_s"] = best_makespan(dur, k)
                if layout == "together":
                    qa, msga, rnda = greedy_auction(dur, k)
                    row["auction"] = {"makespan_s": round(makespan(qa, dur)[0], 1),
                                      "flying_s": round(makespan(qa, dur)[1], 1),
                                      "messages": msga, "rounds": rnda, "queues": qa}
                # failure: drone 1 drops out after its first flight; the rest re-run CBBA on what is left
                if q[1]:
                    done = {qq[0] for qq in q if qq}
                    left = [j for j in range(len(tasks)) if j not in done]
                    alive = [d for d in range(k) if d != 1]
                    sub = [[dur[j][d] for d in alive] for j in left]
                    sub_links = links_for([pads[d] for d in alive], radio)
                    if left and connected(sub_links):
                        qf, msgf, rndf, conff = cbba(sub, len(alive), sub_links)
                        covered = sorted(left[j] for qq in qf for j in qq)
                        row["failure"] = {"flights_left": len(left), "flights_reassigned": len(covered),
                                          "rounds": rndf, "messages": msgf, "conflicts": conff}
                key = f"{field}_{k}_{layout}"
                out[key] = row
                print(key, {kk: {x: v for x, v in vv.items() if x not in ("queues",)} if isinstance(vv, dict) else vv
                            for kk, vv in row.items() if kk not in ("pads",)}, flush=True)
    with open(os.path.join(HERE, "results.json"), "w") as f:
        json.dump(out, f, indent=1)
    draw(out)


def draw(out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    os.makedirs(os.path.join(HERE, "charts"), exist_ok=True)
    for field in ("test_field", "real_field"):
        fig, axes = plt.subplots(1, 2, figsize=(10, 3.8))
        ks = [3, 4, 6]
        w = 0.25
        for idx, (lab, key, c) in enumerate((("auction, one flight a round", "auction", "#888888"),
                                             ("CBBA, bundles (pads together)", "cbba", "#2ba39a"),
                                             ("CBBA, bundles (pads spread, neighbours only)", "cbba_s", "#1d4f8f"))):
            ms, msg = [], []
            for k in ks:
                r = out[f"{field}_{k}_{'spread' if key == 'cbba_s' else 'together'}"]
                v = r["cbba"] if key.startswith("cbba") else r["auction"]
                ms.append(v["makespan_s"] / 60)
                msg.append(v["messages"])
            xs = np.arange(len(ks)) + (idx - 1) * w
            axes[0].bar(xs, ms, w, label=lab, color=c)
            axes[1].bar(xs, msg, w, label=lab, color=c)
        for ax, yl in ((axes[0], "mission time (min)"), (axes[1], "messages")):
            ax.set_xticks(range(len(ks)))
            ax.set_xticklabels([f"{k} drones" for k in ks])
            ax.set_ylabel(yl)
        axes[0].legend(fontsize=7)
        fig.suptitle(f"{field.replace('_', ' ').capitalize()}: CBBA with bundles against the one-flight auction",
                     fontsize=10)
        fig.tight_layout()
        fig.savefig(os.path.join(HERE, "charts", f"{field}_cbba.png"), dpi=130)
        plt.close(fig)


if __name__ == "__main__":
    main()
