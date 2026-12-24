"""
Case 16: charging on the pads, with fewer chargers than drones.

Case 15 counts a battery swap as 30 s. Here a drone has to land on a charging pad and charge before its next
flight, and the fleet may share fewer pads than it has drones. That turns the mission into a scheduling
problem: which drone flies which flight, and who charges when.

The model:
  * one battery of 250 energy units per drone, full at the start; every flight of the case 14 plan fits in
    80% of it (20% reserve), and uses its planned energy E = L + 2 * turning (case 4)
  * a drone can only take off with at least E_next + 20% of the battery
  * charging is linear (the constant-current part of a LiPo charge): a full charge takes `ratio` times as long
    as flying a full battery empty. Real drone batteries charge about 2 to 4 times slower than they drain,
    so the default ratio is 3
  * a drone that waits for a charger lands next to the pads and waits, without charging
  * flight times are the stand-in drone's predicted times from case 15 (pads around the base, own height)

Policies compared:
  swap          case 15's 30 s battery swap, as if every drone had a stack of charged batteries
  full          each drone charges to full after every flight; pads are given out first come, first served
  partial       each drone charges only what its next flight needs (E_next + reserve), first come, first served
  shortest      partial charging, and the drone with the shortest charge goes first when several wait
  joint         flights and pad slots planned together: every time, the (drone, flight, pad) with the earliest
                finish is booked next (list scheduling, the auction of case 15 with the chargers as part of the bid)

Run from the repository root:
  python cases/16_charging/charging.py
"""
import argparse
import heapq
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
for sub in ("", "cases/12_qdrone_sim", "cases/13_multi_drone", "cases/15_fleet_auction"):
    sys.path.insert(0, os.path.join(ROOT, sub))
import coordinate as co  # noqa: E402
import auction as au  # noqa: E402

BATTERY = 250.0
RESERVE = 0.2
SWAP = 30.0


def setup(field, k, speed, hover):
    plan = au.load_plan(field)
    tasks = au.make_tasks(plan)
    energy = {t["id"]: float(m["planned_energy"]) for t, m in zip(tasks, plan["missions"])}
    base = plan["missions"][0]["points"][0][:2]
    pads = co.pads_for(base, k)
    alts = [co.ALT0 + co.DALT * d for d in range(k)]
    times = au.Times(speed, hover)
    dur = {t["id"]: [times(t, pads[d], alts[d]) for d in range(k)] for t in tasks}
    return plan, tasks, energy, base, dur


def charge_rate(tasks, energy, dur, ratio):
    """Energy units per second while charging: a full battery charges `ratio` times slower than it drains."""
    sec_per_unit = sum(dur[t["id"]][0] for t in tasks) / sum(energy.values())
    endurance = BATTERY * sec_per_unit                      # seconds of flying on a full battery
    return BATTERY / (ratio * endurance), endurance


def simulate_queues(queues, energy, dur, k, pads, rate, policy):
    """Fixed flight queues per drone (zones), event simulation of the chargers.
    Returns finish time, a timeline [(drone, kind, start, end, label)] and the total wait."""
    battery = [BATTERY] * k
    pos = [0] * k                                           # next flight in each queue
    free_pads = list(range(pads))
    waiting = []                                            # (arrival time, charge needed, drone, target)
    events = [(0.0, 0, "landed", d, None) for d in range(k)]   # (time, order, kind, drone, pad)
    heapq.heapify(events)
    order = k
    timeline, wait, finish = [], 0.0, 0.0

    def take_off(d, t):
        nonlocal order, finish
        f = queues[d][pos[d]]
        timeline.append((d, "fly", t, t + dur[f][d], f"flight {f + 1}"))
        battery[d] -= energy[f]
        pos[d] += 1
        finish = max(finish, t + dur[f][d])
        order += 1
        heapq.heappush(events, (t + dur[f][d], order, "landed", d, None))

    def give_pads(t):
        nonlocal order, wait
        key = (lambda w: w[0]) if policy in ("full", "partial") else (lambda w: (w[1], w[0]))
        waiting.sort(key=key)
        while free_pads and waiting:
            arr, amount, d, target = waiting.pop(0)
            p = free_pads.pop(0)
            if t > arr:
                timeline.append((d, "wait", arr, t, ""))
                wait += t - arr
            timeline.append((d, "charge", t, t + amount / rate, f"pad {p + 1}"))
            battery[d] = target
            order += 1
            heapq.heappush(events, (t + amount / rate, order, "charged", d, p))

    while events:
        t, _, kind, d, p = heapq.heappop(events)
        if kind == "charged":
            free_pads.append(p)
            free_pads.sort()
            take_off(d, t)
        elif pos[d] < len(queues[d]):
            f = queues[d][pos[d]]
            need = energy[f] + RESERVE * BATTERY
            if policy == "swap":
                if t > 0:
                    timeline.append((d, "swap", t, t + SWAP, ""))
                    t += SWAP
                battery[d] = BATTERY
                take_off(d, t)
            elif battery[d] >= need:
                take_off(d, t)
            else:
                target = BATTERY if policy == "full" else need
                waiting.append((t, target - battery[d], d, target))
        give_pads(t)
    return finish, timeline, wait


def simulate_joint(tasks, energy, dur, k, pads, rate):
    """Flights and charger slots planned together: repeatedly book the (drone, flight, pad) that finishes first."""
    battery = [BATTERY] * k
    free_at = [0.0] * k
    pad_free = [0.0] * pads
    left = [t["id"] for t in tasks]
    timeline, wait, messages = [], 0.0, 0
    while left:
        best = None
        for d in range(k):
            for f in left:
                need = energy[f] + RESERVE * BATTERY
                if battery[d] >= need:
                    fin = free_at[d] + dur[f][d]
                    opt = (fin, d, f, None, free_at[d], 0.0)
                else:
                    p = int(np.argmin(pad_free))
                    start = max(free_at[d], pad_free[p])
                    c = (need - battery[d]) / rate
                    fin = start + c + dur[f][d]
                    opt = (fin, d, f, p, start, c)
                if best is None or opt[:3] < best[:3]:
                    best = opt
            messages += len(left) * (k - 1)                  # each drone broadcasts its best bid
        fin, d, f, p, start, c = best
        if p is not None:
            if start > free_at[d]:
                timeline.append((d, "wait", free_at[d], start, ""))
                wait += start - free_at[d]
            timeline.append((d, "charge", start, start + c, f"pad {p + 1}"))
            pad_free[p] = start + c
            battery[d] = energy[f] + RESERVE * BATTERY
            start += c
        timeline.append((d, "fly", start, start + dur[f][d], f"flight {f + 1}"))
        battery[d] -= energy[f]
        free_at[d] = start + dur[f][d]
        left.remove(f)
    return max(free_at), timeline, wait


def draw(timeline, k, title, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    col = {"fly": "#3b7dd8", "charge": "#e8a33d", "wait": "#d0d0d0", "swap": "#7a7a7a"}
    fig, ax = plt.subplots(figsize=(10, 0.6 * k + 1.6))
    for d, kind, s, e, label in timeline:
        ax.barh(d, (e - s) / 60, left=s / 60, color=col[kind], edgecolor="white", height=0.6)
        if kind == "fly" and e - s > 25:
            ax.text((s + e) / 120, d, label.replace("flight ", "F"), ha="center", va="center", fontsize=7,
                    color="white")
    ax.set_yticks(range(k))
    ax.set_yticklabels([f"drone {d + 1}" for d in range(k)])
    ax.invert_yaxis()
    ax.set_xlabel("time (min)")
    ax.set_title(title, fontsize=11)
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color=c, label=n) for n, c in col.items()], loc="lower right", fontsize=8, ncol=4)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--field", choices=["test_field", "real_field", "both"], default="both")
    ap.add_argument("--ratio", type=float, default=3.0, help="full charge time / flight time on a full battery")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--hover", type=float, default=1.0)
    a = ap.parse_args()
    out = os.path.join(HERE, "charts")
    os.makedirs(out, exist_ok=True)
    fields = ["test_field", "real_field"] if a.field == "both" else [a.field]
    results = {"ratio": a.ratio, "battery": BATTERY, "reserve": RESERVE, "runs": []}
    for field in fields:
        for k, pad_counts in ((3, (3, 2, 1)), (5, (5, 3, 2))):
            plan, tasks, energy, base, dur = setup(field, k, a.speed, a.hover)
            rate, endurance = charge_rate(tasks, energy, dur, a.ratio)
            ids = sorted(t["id"] for t in tasks)
            queues = au.zones([tasks[i] for i in ids], k, base, {i: dur[i][0] + SWAP for i in ids})
            print(f"{field}, {k} drones: {len(tasks)} flights, a full battery flies {endurance:.0f} s and charges in "
                  f"{BATTERY / rate / 60:.1f} min")
            for pads in pad_counts:
                for policy in ("swap", "full", "partial", "shortest", "joint"):
                    if policy == "swap" and pads != k:
                        continue
                    if policy == "joint":
                        T, tl, w = simulate_joint(tasks, energy, dur, k, pads, rate)
                    else:
                        T, tl, w = simulate_queues(queues, energy, dur, k, pads, rate, policy)
                    busy = sum(e - s for _, kind, s, e, _ in tl if kind == "charge")
                    row = {"field": field, "drones": k, "pads": pads, "policy": policy, "time_min": round(T / 60, 2),
                           "wait_min": round(w / 60, 2), "charger_use": round(busy / (pads * T), 3) if T else 0,
                           "flights": len(tasks)}
                    results["runs"].append(row)
                    print(f"  {pads} pads  {policy:9s} {T / 60:6.1f} min, waiting {w / 60:5.1f} min, "
                          f"chargers busy {row['charger_use']:.0%}")
                    if k == 3 and policy in ("partial", "joint", "full") or policy == "swap" and k == 3:
                        draw(tl, k, f"{field.replace('_', ' ')}, {k} drones, {pads} pad{'s' * (pads > 1)}: {policy}"
                             f" ({T / 60:.1f} min)", os.path.join(out, f"{field}_{k}d_{pads}p_{policy}.png"))
    with open(os.path.join(HERE, "results.json"), "w") as f:
        json.dump(results, f, indent=1)


if __name__ == "__main__":
    main()
