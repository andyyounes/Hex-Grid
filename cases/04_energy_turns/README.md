# Case 4: energy, turns and emergency stops

## Energy and turns

A drone slows down and uses extra battery at every turn. Energy is modelled as path length plus 2 distance units per radian of turning, and an energy-aware 2-opt optimizes that instead of length. It starts from three paths: the shortest path, the shortest path started from lawnmower rows, and plain lawnmower rows.

### Test field

**Energy before and after energy 2-opt**

![Energy before and after energy 2-opt](charts/test_field_energy_turns_1_energy.png)

**Total turning**

![Total turning](charts/test_field_energy_turns_2_turning.png)

**Lowest-energy path**

![Lowest-energy path](charts/test_field_energy_turns_3_lowest_energy_path.png)

### Real field

**Energy before and after energy 2-opt**

![Energy before and after energy 2-opt](charts/real_field_energy_turns_1_energy.png)

**Total turning**

![Total turning](charts/real_field_energy_turns_2_turning.png)

**Lowest-energy path**

![Lowest-energy path](charts/real_field_energy_turns_3_lowest_energy_path.png)

| Field | Path | Energy | Length | Turning | Turns |
|---|---|---|---|---|---|
| Test | shortest path (NN + 2-opt + Or-opt) | 1394.9 | 839.9 | 15900° | 179 |
| Test | **lawnmower rows + energy 2-opt** | **1163.8** | 969.0 | 5580° | 62 |
| Real | shortest path (NN + 2-opt + Or-opt) | 2523.1 | 1467.6 | 30240° | 334 |
| Real | **lawnmower + 2-opt + Or-opt, then energy 2-opt** | **2033.1** | 1590.0 | 12692° | 156 |

The lowest-energy path is 8 to 15% longer than the shortest one but turns far less, which saves 17 to 19% energy. Straight lawnmower rows are a good start once turns count, which matches what farm machinery does.

## Emergency stops

Two safety questions on top of energy:

1. **Emergency reserve.** 20% of the battery (250 energy units) is kept back for emergencies, so each flight may use at most 200. The lowest-energy tour is cut into flights by dynamic programming (fewest flights first).
2. **Safe landing.** A hexagon is a safe landing spot when all six neighbours are free and the ground under it is low risk. For each route, the distance from every stop to the nearest safe spot is measured.

### Test field

**Safe landing hexagons and flights with a 20% reserve**

![Safe landing hexagons and flights with a 20% reserve](charts/test_field_emergency_stops_1_safe_landing.png)

**Flights needed**

![Flights needed](charts/test_field_emergency_stops_2_flights.png)

### Real field

**Safe landing hexagons and flights with a 20% reserve**

![Safe landing hexagons and flights with a 20% reserve](charts/real_field_emergency_stops_1_safe_landing.png)

**Flights needed**

![Flights needed](charts/real_field_emergency_stops_2_flights.png)

| | Test field | Real field |
|---|---|---|
| Flights by distance only (sweep) | 4 | 7 |
| Flights by energy, no reserve | 6 | 11 |
| Flights by energy, 20% reserve | 8 | 15 |
| Safe landing hexagons | 88 of 236 | 145 of 405 |
| Worst distance to a safe landing spot | 10.4 | 17.3 |
| Route within one hexagon of a safe spot | 82% | 79% |

Counting turns adds 2 to 4 flights over distance alone, and the 20% reserve adds 2 to 4 more.

The turn cost of 2 per radian and the 20% reserve are assumptions; change them with `--turn-cost` and in `run()`.
