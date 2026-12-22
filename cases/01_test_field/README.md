# Case 1: test field

A generated field, 60 units wide (hexagon radius 2): a lake, a steep ridge with a gap, a small pond and my custom fence from `Test_13`. Water is found by colour and steep ground by slope.

![Routes](routes.png)
![Comparison](comparison.png)

| | Result |
|---|---|
| Hexagons | 173 in the fence, 37 no-go, 136 free |
| Grid placement | original 130 hexagons in one path, optimized **136** (grid search after 52 tries; GA 64; Monte Carlo 220) |
| Border strip covered | 77.0% → 86.0% |
| Start to goal | all planners 58.9; opened: A\* 33, D\* Lite 67, BFS 116, Dijkstra 123, greedy best-first 18 |
| Replanning (1 / 7 new no-go hexagons) | D\* Lite repair 30 / 78, A\* redo 22 / 59, Dijkstra redo 127 / 75 |
| Coverage path | NN + 2-opt + Or-opt **471.1**, no repeats, equal to the lower bound (optimal); lawnmower + 2-opt + Or-opt 478.0; nearest neighbour 571.6; lawnmower rows alone 665.1 |
| Old `Test_13` method | 609.6, with 4 legs over no-go zones |
| Battery 180 per charge | sweep: 3 flights, 520; flying over allowed: 3 flights, 505; one tour split: 4 flights, 520 |

Open `index.html` in a browser to toggle the routes and tap a hexagon to plan A\* to it.
