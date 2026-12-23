# Case 1: test field modelled on my drone photo

A generated field, 60 units wide (hexagon radius 2), laid out like my drone photo: the same irregular photo outline, dusty soil, dirt roads (two joining from the left, a long diagonal at the bottom, one at the top), shrubs scattered along the roads, a large vegetation patch on the right and a building in the middle.

The no-go zones are segmented from the image's colours, the way a real orthophoto would be:

- **Shrubs and vegetation:** excess green index ExG = 2g − r − b on chromatic coordinates, above 0.08.
- **Building:** red roof, red clearly above green and blue.
- **Dirt roads:** bright, low-saturation pixels. These are a soft cost (case 3), not blocked.

### The field

**Generated field, modelled on my drone photo**

![Generated field, modelled on my drone photo](charts/field_preview_1_field.png)

**Segmentation**

![Segmentation](charts/field_preview_2_segmentation.png)

### Routes

**Before: original grid, straight-line nearest neighbour**

![Before: original grid, straight-line nearest neighbour](charts/routes_1_before.png)

**After: optimized grid, one path going around no-go zones**

![After: optimized grid, one path going around no-go zones](charts/routes_2_after.png)

**Start to goal with each planner**

![Start to goal with each planner](charts/routes_3_start_to_goal.png)

**New no-go zone found mid-flight: D* Lite repair**

![New no-go zone found mid-flight: D* Lite repair](charts/routes_4_replanning.png)

**Battery subzones**

![Battery subzones](charts/routes_5_battery.png)

**Drone allowed to fly over no-go zones**

![Drone allowed to fly over no-go zones](charts/routes_6_fly_over.png)

### Algorithm comparison

**Start to goal: route length**

![Start to goal: route length](charts/comparison_1_route_length.png)

**Start to goal: hexagons opened**

![Start to goal: hexagons opened](charts/comparison_2_hexagons_opened.png)

**Replanning: hexagons opened**

![Replanning: hexagons opened](charts/comparison_3_replanning.png)

**Coverage path length**

![Coverage path length](charts/comparison_4_coverage.png)

**Battery subzones: total distance**

![Battery subzones: total distance](charts/comparison_5_battery.png)

**Grid placement search**

![Grid placement search](charts/comparison_6_placement_search.png)

| | Result |
|---|---|
| Hexagons | 265 in the field, 29 no-go, 236 free |
| Grid placement | original 221 hexagons in one path, optimized **235** (GA after 145 tries; grid search 232, Monte Carlo 230) |
| Edge coverage | area 86.7% → 91.8%; border strip 54.9% → 69.5% |
| Start to goal | exact planners 72.7; opened: D\* Lite 52, A\* 103, BFS 234, Dijkstra 234; greedy best-first 76.2 with 23 opened |
| Replanning (1 / 7 new no-go hexagons) | **D\* Lite repair 26 / 20**, A\* redo 93 / 79, Dijkstra redo 233 / 227 |
| Coverage path | NN + 2-opt + Or-opt **839.9**, 5 repeats (lower bound 817.5); lawnmower + 2-opt + Or-opt 881.2; nearest neighbour 1110.1; lawnmower rows alone 1200.8 |
| Flying over allowed | 822.6 |
| Forced fly-overs | 1 hexagon is walled in by shrubs, so the path flies over twice to reach it |
| Old `Test_13` method | 935.5, with 24 legs over no-go zones |
| Battery 250 per charge | sweep: 4 flights, 926; flying over allowed: 4 flights, 868; one tour split: 4 flights, 916 |

Open `index.html` in a browser to toggle the routes and tap a hexagon to plan A\* to it.
