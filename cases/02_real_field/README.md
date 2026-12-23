# Case 2: real field from my segmentation heatmap

I no longer have the original drone photo, only the segmentation heatmap laid over it (`segmentation_heatmap.jpg`).

1. The old hexagon lines drawn on the image are removed (white pixels are filled from their neighbours).
2. Red, orange and yellow (hue up to 75 degrees, saturation above 0.38, brightness above 0.3) is no-go. Holes inside each no-go area are filled.
3. The dark border around the photo is outside the field, and the field outline is the convex hull of the photo.
4. The image is padded to a square so the field is not stretched, and scaled to 80 units wide (hexagon radius 2).

### From heatmap to no-go mask

**Segmentation heatmap with the old hexagon lines**

![Segmentation heatmap with the old hexagon lines](charts/mask_preview_1_heatmap.png)

**Hexagon lines removed**

![Hexagon lines removed](charts/mask_preview_2_lines_removed.png)

**No-go mask and field outline**

![No-go mask and field outline](charts/mask_preview_3_no_go_mask.png)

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
| Hexagons | 466 in the field, 61 no-go, 405 free |
| Grid placement | original 403 hexagons in one path, optimized **404** (grid search; Monte Carlo 402, GA 399) |
| Edge coverage | area 90.1% → 90.3%; border strip 74.3% → 69.3% (the extra hexagon costs some border) |
| Start to goal | all planners 86.6; opened: A\* and D\* Lite 164, BFS 398, Dijkstra 400, greedy best-first 27 |
| Replanning (1 / 7 new no-go hexagons) | **D\* Lite repair 5 / 7**, A\* redo 84 / 67, Dijkstra redo 398 / 390 |
| Coverage path | lawnmower + 2-opt + Or-opt **1465.3**, 16 repeats; NN + 2-opt + Or-opt 1467.6; nearest neighbour 1962.9; lower bound 1403.0 |
| Flying over allowed | 1413.7 |
| Forced fly-overs | 1 hexagon is walled in by no-go zones, so the path flies over a zone twice to reach it |
| Old `Test_13` method | 1765.5, with 42 legs over no-go zones |
| Battery 250 per charge | sweep: 7 flights, 1696; flying over allowed: 7 flights, 1552; one tour split: 8 flights, 1729 |

Run from the repo root: `python run_cases.py`, then `python cases/02_real_field/make_mask_preview.py` for the mask image.
