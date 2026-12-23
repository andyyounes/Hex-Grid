# Case 13: several QDrones flying at once

Every route is planned before take-off, so the drones can be coordinated ahead of time instead of reacting to each other in the air. The flights of [case 4](../04_energy_turns) are shared among 2, 3 or 4 QDrone 2s that fly at the same time. Departure times and flight heights are chosen so that no two drones ever come closer than a safety distance. Each drone flies with the PID controller of [case 12](../12_qdrone_sim) and stops at every hexagon centre.

![Three drones on the test field](charts/three_drones_test_field.gif)

## Run

```bash
python cases/13_multi_drone/coordinate.py              # plans for 1-4 drones, then flies 3 together (stand-in drones)
python cases/13_multi_drone/plot_fleet.py
python cases/13_multi_drone/coordinate.py --backend qlabs --field test_field --drones 3 --strategy layers
```

With a qvl that has no QDrone 2 library, use `--backend qlabs-shape --time-scale 3`: each drone is drawn live in QLabs with basic shapes, in its own colour.

With `--backend qlabs`, open QLabs and the QDrone 2 Plane workspace first. The script builds the fence, the no-go blocks and one landing pad per drone, then spawns one QDrone 2 on each pad.

## Method

This is prioritized planning (Erdmann & Lozano-Pérez 1987): drones are planned one after another, and each one treats the drones planned before it as moving obstacles.

1. **Share the flights.** The longest remaining flight always goes to the drone that is free earliest (LPT scheduling, Graham 1969). Between flights a drone waits $T_{\text{swap}} = 30$ s on its pad for a battery swap.
2. **Pads.** Drone $k$ of $K$ gets its own pad on a 1.5 m ring around the base, $(x_b + 1.5\cos\theta_k,\; y_b + 1.5\sin\theta_k)$ with $\theta_k = 2\pi k / K + \pi/4$.
3. **Predict.** Each flight's trajectory $x_f(t)$ is predicted by flying it alone with the case 12 controller and stand-in drone.
4. **Delay until clear.** For drone $k$, each flight starts at the earliest time $s$, in 1 s steps, such that for every drone $j$ already planned

$$
\lVert x_f(t - s)_{xy} - x_j(t)_{xy} \rVert \ge d_{\text{safe}} \quad \text{or} \quad |z_f(t - s) - z_j(t)| \ge h_{\text{safe}} \qquad \forall t
$$

with $d_{\text{safe}} = 1.0$ m and $h_{\text{safe}} = 0.8$ m. A parked drone counts too, sitting on its pad at $z = 0$.

Three strategies are compared:

| Strategy | Heights | Delays |
|---|---|---|
| no coordination | all at 1.5 m | none |
| departure delays | all at 1.5 m | step 4 |
| height layers | drone $k$ at $1.5 + 1.0\,k$ m | step 4, for climbs and descents |

When the fleet flies, an **online safety hold** watches each drone. If a drone's next step would bring it within the safety distance of a higher-priority drone, it holds still for that step. The highest-priority drone never holds, so the drones can't all wait on each other.

## Results (stand-in drones)

![Time, test field](charts/fleet_1_time_test.png)

![Time, real field](charts/fleet_2_time_real.png)

![Conflicts, test field](charts/fleet_3_conflicts_test.png)

![Conflicts, real field](charts/fleet_4_conflicts_real.png)

Time to cover the whole field, in minutes (closest approach between any two airborne drones in brackets):

| Field | Drones | No coordination | Departure delays | Height layers |
|---|---|---|---|---|
| test | 1 | 18.1 | | |
| test | 2 | 9.0 (0.76 m, 3 conflicts) | 9.1 (1.23 m) | 9.0 (1.05 m) |
| test | 3 | 6.5 (0.88 m, 1 conflict) | 7.8 (1.03 m) | 6.7 (1.01 m) |
| test | 4 | 4.4 (0.03 m, 12 conflicts) | 5.4 (1.09 m) | 4.4 (1.01 m) |
| real | 1 | 33.2 | | |
| real | 2 | 17.5 (0.02 m, 4 conflicts) | 17.8 (1.27 m) | 17.8 (1.00 m) |
| real | 3 | 11.0 (0.01 m, 11 conflicts) | 11.1 (1.01 m) | 11.3 (1.00 m) |
| real | 4 | 8.6 (0.07 m, 19 conflicts) | 9.0 (1.05 m) | 9.0 (1.06 m) |

- **Without coordination** the drones come within centimetres of each other on the real field: 19 conflicts with four drones.
- **Departure delays alone** keep every pair apart but cost up to 2 minutes with four drones on the test field, because a drone may wait on its pad until a crossing route is clear.
- **Height layers** keep every pair apart for almost no delay (3 s at most). The only cost is the longer climb to the higher layers, so they are the default. Three drones finish the real field in 11.3 min instead of 33.2 with one.

Flying three drones together with height layers reproduced the plan: 6.6 min on the test field and 11.3 min on the real field, closest approach 1.0 m, no safety holds and no collisions.

![Schedule, real field](charts/three_drones_real_field_1_schedule.png)

![Each drone's share, real field](charts/three_drones_real_field_2_paths.png)

## Limitations

- Height layers need room above the field. A real flight height is set by the camera footprint, and at different heights each drone's photos have a different ground resolution.
- Rotor downwash from a drone above can push one below, even when they are 1 m apart in height. The 0.8 m vertical safety distance is a choice, not measured.
- The flights are shared before take-off. If a drone has to land early, its remaining hexagons are not handed to another drone.
- The fleet has only been flown with stand-in drones here. The QLabs version needs QLabs on a local computer.
