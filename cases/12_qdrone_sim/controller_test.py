"""
P against PID position control on the stand-in QDrone (velocity lag tau = 0.35 s), with and without a steady wind.

1. Step response: hovering at 1.5 m, the target jumps 2 m sideways; the drone must stop on it and hold it.
2. A whole mission (test field, flight 1): settle time, overshoot past each stop, and the largest drift
   from the hexagon centre while hovering for the photo.

Closed loop with the lagged inner loop (tau v' = v_cmd - v) and v_cmd = Kp e - Kd v gives
    tau e'' + (1 + Kd) e' + Kp e = 0,   omega_n = sqrt(Kp / tau),   zeta = (1 + Kd) / (2 sqrt(Kp tau))
With Kp = 2.0 and tau = 0.35: P alone has zeta = 0.60; Kd = 0.3 raises it to 0.78. The stand-in's
acceleration limit (1.5 m/s^2) also matters, so the final gains (Kp 2.0, Ki 1.0, Kd 0.3) come from a grid
search on the step response with and without wind. Ki removes the steady offset that a constant wind leaves
under P control: e_ss = w / Kp, which is larger than the 8 cm a stop needs once w > 0.16 m/s.

Run from the repository root:  python cases/12_qdrone_sim/controller_test.py
"""
import json
import math
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, ROOT)
import plot_results as pr  # noqa: E402
import qdrone_missions as qm  # noqa: E402

DT, WIND = 0.05, 0.4


def step_response(kind, wind, T=12.0):
    dr = qm.KinematicDrone(wind=(0.0, wind))
    dr.p = np.array([0.0, 0.0, 1.5])
    ctrl = qm.make_controller(kind)
    target = np.array([2.0, 0.0, 1.5])
    t, rows, v = 0.0, [], np.zeros(3)
    p = dr.p.copy()
    while t < T:
        p, _, v, _ = dr.step(ctrl(target - p, v, DT, 1.0), DT)
        t += DT
        rows.append([t, p[0] - 2.0, p[1]])
    return np.array(rows)


def main():
    out = {"step": {}, "mission": {}}
    fig, axes = plt.subplots(1, 3, figsize=(21, 6))
    styles = {("p", 0.0): ("#bbbbbb", "-"), ("pid", 0.0): ("#2a9d8f", "-"),
              ("p", WIND): ("#e63946", "--"), ("pid", WIND): ("#1d3557", "--")}
    for (kind, wind), (col, ls) in styles.items():
        r = step_response(kind, wind)
        lab = f"{kind.upper()}, {'wind %.1f m/s' % wind if wind else 'no wind'}"
        axes[0].plot(r[:, 0], r[:, 1], ls, color=col, linewidth=2, label=lab)
        axes[1].plot(r[:, 0], r[:, 2] * 100, ls, color=col, linewidth=2, label=lab)
        over = max(0.0, float(r[:, 1].max()))
        settle = next((float(r[i, 0]) for i in range(len(r)) if np.all(np.hypot(r[i:, 1], r[i:, 2]) < 0.05)), None)
        out["step"][lab] = {"overshoot_cm": round(100 * over, 1), "settle_5cm_s": settle,
                            "final_offset_cm": round(100 * float(np.hypot(r[-1, 1], r[-1, 2])), 1)}
    axes[0].axhline(0, color="#999", linewidth=0.8)
    axes[0].set_xlabel("time (s)")
    axes[0].set_ylabel("distance from the waypoint along the move (m)")
    sp, spid = out["step"]["P, no wind"], out["step"]["PID, no wind"]
    axes[0].set_title(f"2 m move to a waypoint: P overshoots {sp['overshoot_cm']:.0f} cm, "
                      f"PID {spid['overshoot_cm']:.0f} cm")
    axes[0].legend()
    axes[1].axhline(0, color="#999", linewidth=0.8)
    axes[1].set_xlabel("time (s)")
    axes[1].set_ylabel("sideways drift from the waypoint (cm)")
    pw, pidw = out["step"][f"P, wind {WIND:.1f} m/s"], out["step"][f"PID, wind {WIND:.1f} m/s"]
    axes[1].set_title(f"Wind of {WIND} m/s from the side: P stays {pw['final_offset_cm']:.0f} cm off,\n"
                      f"PID's integral term brings it back to {pidw['final_offset_cm']:.0f} cm")
    axes[1].legend()

    flights, _, _ = qm.load_missions("test_field", 0.25)
    labels, rows = [], []
    for wind in (0.0, WIND):
        for kind in ("p", "pid"):
            res = qm.fly(qm.KinematicDrone(wind=(0.0, wind)), flights[0], 1.5, 1.0, 1.0, DT, controller=kind)
            lab = f"{kind.upper()}, {'wind' if wind else 'calm'}"
            out["mission"][lab] = {k: res[k] for k in ("completed", "time_s", "stops_made", "settle_s_mean",
                                                       "overshoot_m_max", "hover_error_m_max")}
            labels.append(lab)
            rows.append(res)
    ax = axes[2]
    x = np.arange(len(labels))
    ok = [r["completed"] for r in rows]
    ax.bar(x - 0.2, [100 * r["hover_error_m_max"] if o else 0 for r, o in zip(rows, ok)], 0.4, color="#457b9d",
           label="largest drift while hovering (cm)")
    ax.bar(x + 0.2, [100 * r["overshoot_m_max"] if o else 0 for r, o in zip(rows, ok)], 0.4, color="#f4a261",
           label="largest overshoot past a stop (cm)")
    for i, (r, o) in enumerate(zip(rows, ok)):
        txt = f"{r['time_s']:.0f} s" if o else "never stops:\nwind pushes it\n20 cm off"
        ax.text(i, (max(100 * r["hover_error_m_max"], 100 * r["overshoot_m_max"]) if o else 0) + 0.3, txt,
                ha="center", va="bottom")
    ax.set_xticks(x, labels)
    ax.set_ylabel("cm")
    ax.set_ylim(0, 1.35 * max(100 * max(r["hover_error_m_max"], r["overshoot_m_max"]) for r in rows))
    ax.set_title(f"Test field flight 1, {rows[0]['stops_made']} stops (flight time on top)\n"
                 f"with a {WIND} m/s wind only PID can hold each hexagon centre")
    ax.legend(loc="upper left")
    fig.tight_layout()
    pr.save_panels(fig, os.path.join(HERE, "controller.png"), names=["step", "wind", "mission"])
    plt.close(fig)
    with open(os.path.join(HERE, "controller_results.json"), "w") as f:
        json.dump(out, f, indent=1)
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
