# Case 16: charging on the pads, with fewer chargers than drones

Case 15 counts a battery swap as 30 s, as if every drone had a stack of charged batteries. Here a drone has to land and charge before its next flight, and the fleet may have fewer chargers than drones. That makes the mission a scheduling problem: which drone flies which flight, and who charges when.

## Model

- One battery of $B = 250$ energy units per drone, full at the start. Every flight of the case 14 plan fits in 80% of it, and uses its planned energy $E = L + 2\Theta$ (case 4).
- A drone may take off only with at least $E_\text{next} + 0.2B$ in its battery.
- Charging is linear, which is the constant-current part of a LiPo charge. A full charge takes `ratio` times as long as flying a full battery empty. Drone batteries charge about 2 to 4 times slower than they drain, so the default ratio is 3. On these plans a full battery flies about 2.5 min, so a full charge takes 7 to 8 min.
- A drone that has to wait for a charger lands next to the pads and waits, without charging.
- Flight times are the stand-in drone's predicted times (case 15: pads around the base, each drone at its own height).

## Policies

| policy | who charges how much | who goes first |
|---|---|---|
| swap | (case 15: a 30 s battery swap) | |
| full | every drone charges to full after each flight | first come, first served |
| partial | only what its next flight needs, $E_\text{next} + 0.2B$ | first come, first served |
| shortest | partial | the shortest charge first |
| joint | partial | flights and charger slots booked together: every time, the (drone, flight, charger) that finishes first is booked next. This is case 15's auction with the chargers in the bid. |

The first four use the zones of case 15 (each drone keeps its own piece of the field). Joint gives the flights out as it goes.

## Results (mission time in minutes, stand-in drones, ratio 3)

| | test field, 3 drones | test field, 5 drones | real field, 3 drones | real field, 5 drones |
|---|---|---|---|---|
| battery swap (case 15) | 5.4 | 4.6 | 10.6 | 6.4 |
| one charger per drone, full | 11.0 | 9.9 | 28.6 | 16.1 |
| one charger per drone, partial | 10.8 | 9.8 | 28.5 | **15.0** |
| one charger per drone, joint | 11.3 | 10.0 | **28.2** | 15.3 |
| 2 chargers (test 3 drones), 3 (5 drones), full | 17.3 | 9.9 | 31.3 (2 chargers) | 21.1 |
| same, partial | **15.8** | **9.8** | 32.2 | 19.0 |
| same, shortest | **15.8** | **9.8** | 32.2 | 18.3 |
| same, joint | 16.5 | 10.0 | **30.2** | **17.8** |
| 1 charger (3 drones), 2 chargers (5 drones), full | 23.8 | 9.9 | 54.9 | 25.8 |
| same, partial | **22.3** | **9.8** | **52.4** | 23.0 |
| same, shortest | **22.3** | **9.8** | 54.0 | **22.9** |
| same, joint | **22.3** | 10.0 | **52.4** | 23.1 |

- Charging, not flying, sets the mission time. Even with one charger per drone the mission takes 2 to 3 times as long as with battery swaps, because every flight after the first waits for a charge.
- Charging only what the next flight needs is never worse than charging to full, and saves up to 2.6 min (real field, 5 drones, 2 chargers).
- With few chargers, planning flights and charger slots together (joint) helps most on the real field: 30.2 instead of 31.3 to 32.2 min with 3 drones and 2 chargers, and 17.8 instead of 18.3 to 21.1 min with 5 drones and 3 chargers. On the test field there are only 7 flights. With 5 drones, most drones fly once and never need a charger, so the number of chargers doesn't matter (9.8 to 10.0 min everywhere).
- A queue rule alone (shortest first) helps or hurts by a little: it cuts waiting but can leave a drone with a long flight waiting last.

These are the policies the [charger scenario](../17_scenarios) flies with the stand-in drones and in QLabs.

![Real field, 3 drones, 2 chargers, joint](charts/real_field_3d_2p_joint.png)

![Real field, 3 drones, 2 chargers, partial](charts/real_field_3d_2p_partial.png)

![Test field, 3 drones, battery swap](charts/test_field_3d_3p_swap.png)

## Run

```
python cases/16_charging/charging.py                 # both fields, 3 and 5 drones
python cases/16_charging/charging.py --ratio 2       # a faster charger
```

## Limits

- A charger is a slot on the ground, not a place: a drone charges without flying to it.
- Charging is linear. A real LiPo slows down for the last 10 to 20% (constant voltage), which makes partial charging look even better.
- The flights are fixed by the case 14 plan. Shorter flights could fit the charge cycles better, which is a question for the battery split itself.
