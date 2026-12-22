# Case 4: energy-aware coverage

A drone slows down and uses extra battery at every turn. Energy is modelled as path length plus 2 distance units per radian of turning, and an energy-aware 2-opt optimizes that instead of length. It starts from three paths: the shortest path, the shortest path started from lawnmower rows, and plain lawnmower rows.

![Test field](test_field_energy_turns.png)
![Real field](real_field_energy_turns.png)

| Field | Path | Energy | Length | Turning | Turns |
|---|---|---|---|---|---|
| Test | shortest path | 831.4 | 471.1 | 10320° | 106 |
| Test | **lawnmower rows + energy 2-opt** | **647.1** | 550.8 | 2760° | 32 |
| Real | shortest path (NN + 2-opt + Or-opt) | 2523.1 | 1467.6 | 30240° | 334 |
| Real | **lawnmower + 2-opt + Or-opt, then energy 2-opt** | **2033.1** | 1590.0 | 12692° | 156 |

The lowest-energy path is 8 to 17% longer than the shortest one but turns far less, which saves 19 to 22% energy. Straight lawnmower rows are a good start once turns count, which matches what farm machinery does.

The turn cost of 2 per radian is an assumption; change it with `--turn-cost`.
