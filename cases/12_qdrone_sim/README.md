# Case 12: flying the missions with a Quanser QDrone 2

Each flight planned in [case 4](../04_energy_turns) (lowest-energy tour, cut into battery flights with a 20% reserve) is flown by a Quanser QDrone 2 in Quanser Interactive Labs (QLabs). The drone takes off at the base, follows the planned route around the no-go zones, hovers at each hexagon centre on its first visit, flies back and lands. Every flight is logged, and the flight times are then fitted to the energy model to check the turn cost that case 4 assumed.

![Test field, flight 1](charts/kinematic_test_flight_1.gif)

## Files

| File | What it does |
|---|---|
| `qdrone_missions.py` | loads the flights, flies them in QLabs or with a stand-in drone, writes `logs/` |
| `analyse.py` | fits the flight times, draws the charts and the animation |
| `logs/<backend>_<field>/flight_XX.json` | time, position and speed every 0.05 s, plus the planned stops |
| `analysis_<backend>.json` | fitted coefficients and the per-flight numbers |

## Run

Kinematic stand-in (no QLabs needed):

```bash
python cases/12_qdrone_sim/qdrone_missions.py --backend kinematic
python cases/12_qdrone_sim/analyse.py --backend kinematic
```

In QLabs:

1. Install Quanser's Python library (`qvl`), which comes with Quanser's QLabs resources.
2. Open QLabs and the QDrone 2 **Plane** workspace (the open warehouse works too with a smaller `--scale`).
3. Run one flight first, with the hexagon centres drawn on the ground:

```bash
python cases/12_qdrone_sim/qdrone_missions.py --backend qlabs --field test_field --flights 1 --markers
python cases/12_qdrone_sim/qdrone_missions.py --backend qlabs            # every flight on both fields
python cases/12_qdrone_sim/analyse.py --backend qlabs
```

| Option | Default | What it does |
|---|---|---|
| `--scale` | 0.25 | metres per field unit; a hexagon is then 1 m across |
| `--altitude` | 1.5 | flight height in metres |
| `--speed` | 1.0 | top speed in m/s |
| `--hover` | 1.0 | seconds at each hexagon centre |
| `--flights` | all | fly only the first N flights |
| `--markers` | off | green discs at free hexagon centres, red at no-go ones |
| `--camera` | overhead | QLabs view: `overhead` or `trailing` |

The QLabs backend uses the QDrone 2 API: `spawn_id` to place the drone, `set_velocity_and_request_state` to send a velocity and read back position, yaw, velocity and collisions, `set_transform_and_dynamics` to reset it to the base before each flight, and `possess` for the camera ([QDrone 2 library](https://qlabs.quanserdocs.com/en/latest/Objects/qdrone2_library.html)). The markers use `QLabsBasicShape` with collisions switched off, so the drone flies through them.

## Controller

The drone holds yaw at 0, so its body frame lines up with the world frame. At every step (0.05 s) it reads its position $p$ and flies toward the next target $w$:

$$
v_{\text{cmd}} =
\begin{cases}
v_{\max}\,\min\!\left(1, \dfrac{\lVert w-p\rVert}{r_{\text{slow}}}\right)\dfrac{w-p}{\lVert w-p\rVert} & \text{if it stops or turns more than } 20^\circ \text{ at } w \\[2ex]
v_{\max}\,\dfrac{w-p}{\lVert w-p\rVert} & \text{if it passes straight through}
\end{cases}
$$

$v_{\text{cmd}}$ is turned into the body frame with the measured yaw $\psi$ before it is sent:

$$
v_{\text{body}} = R_z(-\psi)\,v_{\text{cmd}}
$$

A target counts as reached within 8 cm (24 cm when passing through). Each leg times out after 120 s, and that flight is then marked not completed.

The kinematic stand-in is a point mass with the same velocity input, top speed $v_{\max}$ and acceleration limit $a_{\max} = 1.5$ m/s².

## Fitting the energy model

For each flight: $L$ is the route length in metres, $\Theta$ the total turning in radians, and $S$ the number of hexagons it stops at. A least-squares fit of the flight time

$$
T = a\,L + b\,\Theta + c\,S + d
$$

gives the time cost of one radian of turning next to the time cost of one metre, so the simulated turn cost in field units is

$$
\beta_{\text{sim}} = \frac{b / a}{\text{scale}}
$$

which can be set against the $\beta = 2$ used in case 4 ($E = L + \beta\,\Theta$).

## Results with the kinematic stand-in

All 23 flights (8 on the test field, 15 on the real field) finished with no collisions. The flown paths were 0.4 to 1.6 m shorter than planned, because the drone cuts each corner it passes through.

![Time model](charts/kinematic_flights_1_time_model.png)

| Term | Fitted value |
|---|---|
| per metre, $a$ | 1.85 s |
| per radian of turning, $b$ | 0.13 s |
| per stop, $c$ | 2.27 s (1 s of it is the hover) |
| constant, $d$ | 0.5 s |
| fit, $R^2$ | 0.97 |
| $\beta_{\text{sim}}$ | 0.28 field units per radian |

For this stand-in a turn costs far less than the $\beta = 2$ that case 4 assumed. That is expected: the stand-in already slows down at every stop and sharp turn, so the time a turn costs mostly shows up in $c$, and it has no drag or tilt dynamics. The QLabs run gives the number that matters, since the QDrone 2 model has to tilt to brake and accelerate. If it also comes out well below 2, case 4 should be rerun with the fitted $\beta$.

![Test field, flight 1](charts/kinematic_flights_2_test_flight_1.png)

## Limitations

- The QLabs backend is written from Quanser's documentation and has not been run here, since QLabs needs a licence and runs on a local computer.
- Time stands in for battery use. QLabs does not report battery charge for the QDrone 2, so energy is measured as flight time.
- The field is flat, with no wind and no obstacles; no-go zones are only markers on the ground.
